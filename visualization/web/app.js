/**
 * 1U CubeSat ADCS — 60 FPS Three.js / WebGL 3D Mission Control Simulator
 * Unified Phase 4 Engine: [LIVE SANDBOX (10 Hz RK4 + ANSI C99 SIL)] | [MATLAB REPLAY]
 *
 * Orientation Convention (verified 100% exact against MATLAB Problem 1-5, ADCS Suite & C99 SIL):
 *   - Telemetry q = [q1, q2, q3, q4] is scalar-first passive Orbit -> Body DCM A(q).
 *   - Active Body -> Orbit rotation: p_O = A(q)^T * p_B = THREE.Quaternion(q2, q3, q4, q1).
 *   - Orbit -> ECI rotation: columns [o_x, o_y, o_z] -> R_body2eci = R_orb2eci * R_body2orb.
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { LiveCubeSatEngine, ORBIT_CONSTANTS } from '/web/live_physics.js';

// ============================================================================
// Constants & Unified State
// ============================================================================
const KM_TO_SCENE = 1 / 1000; // 1 Three.js unit = 1000 km -> R_earth = 6.37814
const TRAIL_SAMPLES = 90;
const RAD2DEG = 180 / Math.PI;

const state = {
  // Primary Engine Mode: 'live' (default) | 'replay'
  engine: 'live',
  liveEngine: null,
  liveSpeed: 2, // default 2x so [35,-25,45] Nadir capture happens dramatically in ~10s
  liveRightChart: 'rate', // 'rate' | 'bias' | 'orbit'
  liveTrail: [],
  liveLastTrailT: -1,
  liveLastSnapshotT: -1,
  liveLastOscUpdateMs: 0,
  liveLastOscManeuver: 'none',
  liveLastApKm: -1,
  liveLastPeKm: -1,
  liveLastEarthTitle: '',
  silStatus: { available: false, c99_loc: 1757, malloc_count: 0 },
  cockpitOpen: window.innerWidth >= 1280,

  // Phase 6: Dynamic Scenario & Spacecraft Geometry State
  sharedAssets: null,
  currentSatClass: '1U',
  liveSatClass: '1U',
  zTipDist: 1.48,
  scenariosList: [],
  activeScenarioId: 'default_1u_leo_512km',
  activeScenario: null,
  modalBaseScenario: null,
  modalOpen: false,
  modalTab: 'orbit',
  modalSatClass: '1U',
  replayEnv: {
    sunEci: [0.780303, 0.350136, 0.518201],
    epsDeg: 11.7,
    altKm: 512.0,
    incDeg: 83.0,
  },

  // MATLAB Replay State (100% preserved)
  data: null,
  loaded: false,
  replayReady: false,
  mode: 1, // 1 = MEKF, 2 = Active Control, 3 = FDI
  view: 'split', // 'split' | 'cubesat' | 'earth'
  playing: true,
  speed: 60, // replay sim seconds per real second
  simTime: 0,
  duration: 5400,

  layers: {
    dipole: true,
    umbra: true,
    fov: true,
    wireframe: true,
    vectors: true,
    osculating: true,
    autoOrbit: false,
  },
  bookmarks: {
    start: 0,
    f1: 1250,
    switch: 2200,
    eclipse: 3000,
    f3: 4100,
  },

  // Precomputed fast arrays (Replay)
  pre: {
    qM1True: [],
    qM1Mekf: [],
    qM2Ctrl: [],
    qOrb2Eci: [],
    rEciScene: [],
    bOrb: [],
    sunOrb: [],
    wBi: [],
    mMtq: [],
    zTipM1: [],
    zTipM2: [],
    eclipseIntervals: [],
    rwMax: 1.0,
    sunEci: new THREE.Vector3(0.78, 0.35, 0.518).normalize(),
    R_E: 6.37814,
  },

  // FPS counter
  fpsFrames: 0,
  fpsLastTime: performance.now(),
  lastAnimTime: performance.now(),
};

// Reusable scratch math objects (zero GC pressure at 60 FPS)
const _qA = new THREE.Quaternion();
const _qB = new THREE.Quaternion();
const _qRef = new THREE.Quaternion();
const _qTarget = new THREE.Quaternion();
const _qOrb2Eci = new THREE.Quaternion();
const _qEci2Orb = new THREE.Quaternion();
const _qBody2Eci = new THREE.Quaternion();
const _qGmst = new THREE.Quaternion();
const _qNaiveErr = new THREE.Quaternion();
const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vX = new THREE.Vector3();
const _vY = new THREE.Vector3();
const _vZ = new THREE.Vector3();
const _vPos = new THREE.Vector3();
const _vBOrb = new THREE.Vector3();
const _vSunOrb = new THREE.Vector3();
const _vWBi = new THREE.Vector3();
const _vMtq = new THREE.Vector3();
const _vZAxis = new THREE.Vector3(0, 0, 1);
const _vErrAxis = new THREE.Vector3(0.74, 0.58, 0.34).normalize();
const _m4 = new THREE.Matrix4();
const _sizeVec = new THREE.Vector2();

// ============================================================================
// DOM References
// ============================================================================
const dom = {
  appShell: document.getElementById('app-shell'),
  canvas: document.getElementById('webgl-canvas'),
  stage: document.getElementById('viewport-stage'),
  paneOrbit: document.getElementById('pane-orbit'),
  paneEarth: document.getElementById('pane-earth'),
  loadingOverlay: document.getElementById('loading-overlay'),
  loaderTitle: document.getElementById('loader-title'),
  loaderSub: document.getElementById('loader-sub'),

  missionClock: document.getElementById('mission-clock'),
  brandTitle: document.getElementById('brand-title'),
  brandSub: document.getElementById('brand-sub'),
  orbitStatusPill: document.getElementById('orbit-status-pill'),
  fpsPill: document.getElementById('fps-pill'),
  engineTabs: document.getElementById('engine-tabs'),
  liveScenarioBar: document.getElementById('live-scenario-bar'),
  selScenario: document.getElementById('sel-scenario'),
  btnScenarioBuilder: document.getElementById('btn-scenario-builder'),
  liveTopBadges: document.getElementById('live-top-badges'),
  liveStPill: document.getElementById('live-st-pill'),
  liveFdiPill: document.getElementById('live-fdi-pill'),
  liveFswPill: document.getElementById('live-fsw-pill'),
  modeTabs: document.getElementById('mode-tabs'),
  viewTabs: document.getElementById('view-tabs'),
  btnResetCam: document.getElementById('btn-reset-cam'),
  btnToggleCockpit: document.getElementById('btn-toggle-cockpit'),

  orbitPaneTitle: document.getElementById('orbit-pane-title'),
  earthPaneTitle: document.getElementById('earth-pane-title'),
  legDipoleText: document.getElementById('leg-dipole-text'),
  toastContainer: document.getElementById('toast-container'),

  // Phase 6: 4-Tab Scenario Builder Modal DOM
  scenarioModal: document.getElementById('scenario-modal'),
  sbPresetLoad: document.getElementById('sb-preset-load'),
  btnSbClose: document.getElementById('btn-sb-close'),
  sbName: document.getElementById('sb-name'),
  sbId: document.getElementById('sb-id'),
  sbDesc: document.getElementById('sb-desc'),
  sbTabs: document.getElementById('sb-tabs'),
  sbPanels: [
    document.getElementById('sb-panel-orbit'),
    document.getElementById('sb-panel-spacecraft'),
    document.getElementById('sb-panel-sensors'),
    document.getElementById('sb-panel-actuators'),
  ],
  // Tab 1 derived & inputs
  sbDerR0: document.getElementById('sb-der-r0'),
  sbDerW0: document.getElementById('sb-der-w0'),
  sbDerTorb: document.getElementById('sb-der-torb'),
  sbDerRho: document.getElementById('sb-der-rho'),
  sbDerEkoz: document.getElementById('sb-der-ekoz'),
  sbAltKm: document.getElementById('sb-alt-km'),
  sbIncDeg: document.getElementById('sb-inc-deg'),
  sbRaanDeg: document.getElementById('sb-raan-deg'),
  sbGmst0Deg: document.getElementById('sb-gmst0-deg'),
  sbEpsDeg: document.getElementById('sb-eps-deg'),
  sbRhoOverride: document.getElementById('sb-rho-override'),
  sbSunX: document.getElementById('sb-sun-x'),
  sbSunY: document.getElementById('sb-sun-y'),
  sbSunZ: document.getElementById('sb-sun-z'),
  sbDurationS: document.getElementById('sb-duration-s'),
  sbDtS: document.getElementById('sb-dt-s'),
  // Tab 2 inputs
  sbClassBtns: document.getElementById('sb-class-btns'),
  btnSbFillClass: document.getElementById('btn-sb-fill-class'),
  sbJx: document.getElementById('sb-jx'),
  sbJy: document.getElementById('sb-jy'),
  sbJz: document.getElementById('sb-jz'),
  sbJxy: document.getElementById('sb-jxy'),
  sbJxz: document.getElementById('sb-jxz'),
  sbJyz: document.getElementById('sb-jyz'),
  sbArea: document.getElementById('sb-area'),
  sbCd: document.getElementById('sb-cd'),
  sbQrefl: document.getElementById('sb-qrefl'),
  sbRcpX: document.getElementById('sb-rcp-x'),
  sbRcpY: document.getElementById('sb-rcp-y'),
  sbRcpZ: document.getElementById('sb-rcp-z'),
  sbMresX: document.getElementById('sb-mres-x'),
  sbMresY: document.getElementById('sb-mres-y'),
  sbMresZ: document.getElementById('sb-mres-z'),
  sbDistEn: document.getElementById('sb-dist-en'),
  sbInitRoll: document.getElementById('sb-init-roll'),
  sbInitPitch: document.getElementById('sb-init-pitch'),
  sbInitYaw: document.getElementById('sb-init-yaw'),
  sbInitWx: document.getElementById('sb-init-wx'),
  sbInitWy: document.getElementById('sb-init-wy'),
  sbInitWz: document.getElementById('sb-init-wz'),
  sbInitMode: document.getElementById('sb-init-mode'),
  sbHrwX: document.getElementById('sb-hrw-x'),
  sbHrwY: document.getElementById('sb-hrw-y'),
  sbHrwZ: document.getElementById('sb-hrw-z'),
  // Tab 3 inputs
  sbMagBx: document.getElementById('sb-mag-bx'),
  sbMagBy: document.getElementById('sb-mag-by'),
  sbMagBz: document.getElementById('sb-mag-bz'),
  sbMagSig: document.getElementById('sb-mag-sig'),
  sbSunSig: document.getElementById('sb-sun-sig'),
  sbGyroBx: document.getElementById('sb-gyro-bx'),
  sbGyroBy: document.getElementById('sb-gyro-by'),
  sbGyroBz: document.getElementById('sb-gyro-bz'),
  sbGyroArw: document.getElementById('sb-gyro-arw'),
  sbStSigXy: document.getElementById('sb-st-sig-xy'),
  sbStSigZ: document.getElementById('sb-st-sig-z'),
  sbStRate: document.getElementById('sb-st-rate'),
  sbStRateMax: document.getElementById('sb-st-rate-max'),
  sbStSunKoz: document.getElementById('sb-st-sun-koz'),
  sbStEarthKoz: document.getElementById('sb-st-earth-koz'),
  sbFaultsEn: document.getElementById('sb-faults-en'),
  sbFaultRows: [0, 1, 2].map((i) => ({
    axis: document.getElementById(`sb-flt-ax-${i}`),
    type: document.getElementById(`sb-flt-type-${i}`),
    tStart: document.getElementById(`sb-flt-t0-${i}`),
    tEnd: document.getElementById(`sb-flt-t1-${i}`),
    mag: document.getElementById(`sb-flt-mag-${i}`),
  })),
  // Tab 4 inputs
  sbMtqMax: document.getElementById('sb-mtq-max'),
  sbRwTmax: document.getElementById('sb-rw-tmax'),
  sbRwHmax: document.getElementById('sb-rw-hmax'),
  sbFdiEn: document.getElementById('sb-fdi-en'),
  sbFdiZ: document.getElementById('sb-fdi-z'),
  sbFdiR: document.getElementById('sb-fdi-r'),
  sbTswitch: document.getElementById('sb-tswitch'),
  sbBdot: document.getElementById('sb-bdot'),
  sbKp: document.getElementById('sb-kp'),
  sbKd: document.getElementById('sb-kd'),
  sbDump: document.getElementById('sb-dump'),
  sbSlewMax: document.getElementById('sb-slew-max'),
  sbRateLim: document.getElementById('sb-rate-lim'),
  // Tab 4 Propulsion inputs (Phase 7)
  sbPropType: document.getElementById('sb-prop-type'),
  sbPropMdry: document.getElementById('sb-prop-mdry'),
  sbPropMprop: document.getElementById('sb-prop-mprop'),
  sbPropCthrust: document.getElementById('sb-prop-cthrust'),
  sbPropCisp: document.getElementById('sb-prop-cisp'),
  sbPropEthrust: document.getElementById('sb-prop-ethrust'),
  sbPropEisp: document.getElementById('sb-prop-eisp'),
  sbPropOffx: document.getElementById('sb-prop-offx'),
  sbPropOffy: document.getElementById('sb-prop-offy'),
  sbPropOffz: document.getElementById('sb-prop-offz'),
  sbPropJ234: document.getElementById('sb-prop-j234'),
  // Footer buttons
  btnSbImport: document.getElementById('btn-sb-import'),
  sbImportFile: document.getElementById('sb-import-file'),
  btnSbExport: document.getElementById('btn-sb-export'),
  btnSbSave: document.getElementById('btn-sb-save'),
  btnSbApply: document.getElementById('btn-sb-apply'),
  sbStatusMsg: document.getElementById('sb-status-msg'),

  burnBadge: document.getElementById('burn-badge'),
  phaseBadge: document.getElementById('phase-badge'),
  faultBadge: document.getElementById('fault-badge'),
  fdiBanner: document.getElementById('fdi-alarm-banner'),
  fdiBannerText: document.getElementById('fdi-banner-text'),
  reentryBanner: document.getElementById('reentry-banner'),
  reentryBannerText: document.getElementById('reentry-banner-text'),
  legRef: document.getElementById('leg-ref'),
  legRefText: document.getElementById('leg-ref-text'),
  legTarget: document.getElementById('leg-target'),
  legSt: document.getElementById('leg-st'),
  legCtrlW: document.getElementById('leg-ctrl-w'),
  legCtrlM: document.getElementById('leg-ctrl-m'),
  legApPe: document.getElementById('leg-ap-pe'),
  legTargetOrb: document.getElementById('leg-target-orb'),

  layersPanel: document.getElementById('layers-panel'),
  btnToggleLayers: document.getElementById('btn-toggle-layers'),
  layersChevron: document.getElementById('layers-chevron'),
  chkDipole: document.getElementById('chk-dipole'),
  chkUmbra: document.getElementById('chk-umbra'),
  chkFov: document.getElementById('chk-fov'),
  chkWireframe: document.getElementById('chk-wireframe'),
  chkVectors: document.getElementById('chk-vectors'),
  chkOsculating: document.getElementById('chk-osculating'),
  chkAutoOrbit: document.getElementById('chk-auto-orbit'),

  // Cockpit Drawer DOM
  cockpitDrawer: document.getElementById('cockpit-drawer'),
  btnCloseCockpit: document.getElementById('btn-close-cockpit'),
  // Phase 7: Propulsion & Orbital GNC Cockpit DOM
  cockpitPropulsion: document.getElementById('cockpit-propulsion'),
  btnPropRefuel: document.getElementById('btn-prop-refuel'),
  propEngineToggle: document.getElementById('prop-engine-toggle'),
  btnEngChem: document.getElementById('btn-eng-chem'),
  btnEngElec: document.getElementById('btn-eng-elec'),
  propManeuverGrid: document.getElementById('prop-maneuver-grid'),
  propManualChips: document.getElementById('prop-manual-chips'),
  valGncState: document.getElementById('val-gnc-state'),
  valBurnAlign: document.getElementById('val-burn-align'),
  valOrbAppe: document.getElementById('val-orb-appe'),
  valOrbEi: document.getElementById('val-orb-ei'),
  valOrbDv: document.getElementById('val-orb-dv'),
  valOrbTm: document.getElementById('val-orb-tm'),
  valFuelText: document.getElementById('val-fuel-text'),
  propFuelBar: document.getElementById('prop-fuel-bar'),
  liveAdcsModes: document.getElementById('live-adcs-modes'),
  btnZeroTarget: document.getElementById('btn-zero-target'),
  sliderRoll: document.getElementById('slider-roll'),
  sliderPitch: document.getElementById('slider-pitch'),
  sliderYaw: document.getElementById('slider-yaw'),
  valTargetRoll: document.getElementById('val-target-roll'),
  valTargetPitch: document.getElementById('val-target-pitch'),
  valTargetYaw: document.getElementById('val-target-yaw'),
  chkRateLimit: document.getElementById('chk-rate-limit'),
  faultMatrix: document.getElementById('fault-matrix'),
  btnFdiToggle: document.getElementById('btn-fdi-toggle'),
  fdiToggleState: document.getElementById('fdi-toggle-state'),
  stModeToggle: document.getElementById('st-mode-toggle'),
  cockpitStStatus: document.getElementById('cockpit-st-status'),
  btnKickTumble: document.getElementById('btn-kick-tumble'),
  btnImpulseKick: document.getElementById('btn-impulse-kick'),
  btnJumpEclipse: document.getElementById('btn-jump-eclipse'),
  btnResetNadir: document.getElementById('btn-reset-nadir'),
  chkDisturbances: document.getElementById('chk-disturbances'),
  sliderKp: document.getElementById('slider-kp'),
  sliderKd: document.getElementById('slider-kd'),
  sliderBdot: document.getElementById('slider-bdot'),
  valGainKp: document.getElementById('val-gain-kp'),
  valGainKd: document.getElementById('val-gain-kd'),
  valGainBdot: document.getElementById('val-gain-bdot'),
  fswBackendToggle: document.getElementById('fsw-backend-toggle'),
  silDot: document.getElementById('sil-dot'),
  silStatusText: document.getElementById('sil-status-text'),
  silUsVal: document.getElementById('sil-us-val'),
  silDiffVal: document.getElementById('sil-diff-val'),

  // Telemetry Strip
  valLatLon: document.getElementById('val-latlon'),
  valAltB: document.getElementById('val-alt-b'),
  teleLive: document.getElementById('tele-live'),
  valLiveErr: document.getElementById('val-live-err'),
  valLiveOmega: document.getElementById('val-live-omega'),
  valLiveBias: document.getElementById('val-live-bias'),
  valLiveNis: document.getElementById('val-live-nis'),
  liveFdiAxes: [
    document.getElementById('live-fdi-ax-0'),
    document.getElementById('live-fdi-ax-1'),
    document.getElementById('live-fdi-ax-2'),
  ],
  liveRwBars: [
    document.getElementById('live-rw-bar-x'),
    document.getElementById('live-rw-bar-y'),
    document.getElementById('live-rw-bar-z'),
  ],
  liveRwVals: [
    document.getElementById('live-rw-val-x'),
    document.getElementById('live-rw-val-y'),
    document.getElementById('live-rw-val-z'),
  ],

  teleMode1: document.getElementById('tele-mode-1'),
  teleMode2: document.getElementById('tele-mode-2'),
  teleMode3: document.getElementById('tele-mode-3'),
  valM1Err: document.getElementById('val-m1-err'),
  valM1Bias: document.getElementById('val-m1-bias'),
  valM1TrueBias: document.getElementById('val-m1-true-bias'),
  valM1Status: document.getElementById('val-m1-status'),

  valM2Phase: document.getElementById('val-m2-phase'),
  valM2Omega: document.getElementById('val-m2-omega'),
  valM2Err: document.getElementById('val-m2-err'),
  valM2Mtq: document.getElementById('val-m2-mtq'),
  rwBars: [
    document.getElementById('rw-bar-x'),
    document.getElementById('rw-bar-y'),
    document.getElementById('rw-bar-z'),
  ],
  rwVals: [
    document.getElementById('rw-val-x'),
    document.getElementById('rw-val-y'),
    document.getElementById('rw-val-z'),
  ],

  valM3Naive: document.getElementById('val-m3-naive'),
  valM3Ft: document.getElementById('val-m3-ft'),
  valM3Nis: document.getElementById('val-m3-nis'),
  valM3Status: document.getElementById('val-m3-status'),
  fdiAxes: [
    document.getElementById('fdi-ax-0'),
    document.getElementById('fdi-ax-1'),
    document.getElementById('fdi-ax-2'),
  ],

  // Charts & Transport
  chartLeftTitle: document.getElementById('chart-left-title'),
  chartLeftReadout: document.getElementById('chart-left-readout'),
  chartRightTitle: document.getElementById('chart-right-title'),
  chartRightReadout: document.getElementById('chart-right-readout'),
  liveRightChartTabs: document.getElementById('live-right-chart-tabs'),
  chartLeftCanvas: document.getElementById('chart-left'),
  chartRightCanvas: document.getElementById('chart-right'),

  btnPlay: document.getElementById('btn-play'),
  playIcon: document.getElementById('play-icon'),
  playLabel: document.getElementById('play-label'),

  liveTransport: document.getElementById('live-transport'),
  liveTimeReadout: document.getElementById('live-time-readout'),
  liveSpeedButtons: document.getElementById('live-speed-buttons'),
  btnQuickTumble: document.getElementById('btn-quick-tumble'),
  btnQuickEclipse: document.getElementById('btn-quick-eclipse'),
  btnQuickReset: document.getElementById('btn-quick-reset'),

  replayTransport: document.getElementById('replay-transport'),
  scrubber: document.getElementById('time-scrubber'),
  timeCurrent: document.getElementById('time-current'),
  speedButtons: document.getElementById('speed-buttons'),
  bookmarkButtons: document.getElementById('bookmark-buttons'),
};

// ============================================================================
// Procedural Textures & Deep-Space Environment Map (100% Offline)
// ============================================================================
function createSpaceEnvMap(renderer) {
  const w = 256;
  const h = 128;
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  const ctx = c.getContext('2d');

  const grad = ctx.createLinearGradient(0, 0, 0, h);
  grad.addColorStop(0.0, '#070e20');
  grad.addColorStop(0.45, '#10203e');
  grad.addColorStop(0.65, '#193763');
  grad.addColorStop(1.0, '#2a6bb0');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, w, h);

  const sunG = ctx.createRadialGradient(w * 0.28, h * 0.34, 2, w * 0.28, h * 0.34, 48);
  sunG.addColorStop(0.0, 'rgba(255, 250, 232, 1.0)');
  sunG.addColorStop(0.25, 'rgba(255, 228, 175, 0.72)');
  sunG.addColorStop(1.0, 'rgba(255, 210, 140, 0.0)');
  ctx.fillStyle = sunG;
  ctx.fillRect(0, 0, w, h);

  const fillG = ctx.createRadialGradient(w * 0.76, h * 0.68, 4, w * 0.76, h * 0.68, 56);
  fillG.addColorStop(0.0, 'rgba(130, 200, 255, 0.65)');
  fillG.addColorStop(1.0, 'rgba(56, 130, 220, 0.0)');
  ctx.fillStyle = fillG;
  ctx.fillRect(0, 0, w, h);

  const tex = new THREE.CanvasTexture(c);
  tex.mapping = THREE.EquirectangularReflectionMapping;
  tex.colorSpace = THREE.SRGBColorSpace;

  const pmrem = new THREE.PMREMGenerator(renderer);
  pmrem.compileEquirectangularShader();
  const envRT = pmrem.fromEquirectangular(tex);
  tex.dispose();
  pmrem.dispose();
  return envRT.texture;
}

function createSolarCellTextures() {
  const size = 512;
  const albedoC = document.createElement('canvas');
  albedoC.width = size;
  albedoC.height = size;
  const ctx = albedoC.getContext('2d');

  const baseGrad = ctx.createLinearGradient(0, 0, size, size);
  baseGrad.addColorStop(0, '#071430');
  baseGrad.addColorStop(0.5, '#0c234f');
  baseGrad.addColorStop(1, '#081838');
  ctx.fillStyle = baseGrad;
  ctx.fillRect(0, 0, size, size);

  const cols = 4;
  const rows = 8;
  const cw = size / cols;
  const ch = size / rows;

  for (let r = 0; r < rows; r++) {
    for (let col = 0; col < cols; col++) {
      const x = col * cw;
      const y = r * ch;

      const tint = ((r * 7 + col * 13) % 5) * 3;
      ctx.fillStyle = `rgb(${10 + tint}, ${31 + tint * 2}, ${76 + tint * 3})`;
      ctx.fillRect(x + 3, y + 3, cw - 6, ch - 6);

      ctx.strokeStyle = 'rgba(175, 210, 255, 0.24)';
      ctx.lineWidth = 1;
      for (let fy = y + 9; fy < y + ch - 4; fy += 8) {
        ctx.beginPath();
        ctx.moveTo(x + 4, fy);
        ctx.lineTo(x + cw - 4, fy);
        ctx.stroke();
      }

      ctx.fillStyle = 'rgba(218, 232, 252, 0.72)';
      ctx.fillRect(x + cw * 0.28, y + 3, 2, ch - 6);
      ctx.fillRect(x + cw * 0.72, y + 3, 2, ch - 6);

      ctx.fillStyle = '#c8d6eb';
      ctx.beginPath();
      ctx.moveTo(x + 3, y + 3);
      ctx.lineTo(x + 11, y + 3);
      ctx.lineTo(x + 3, y + 11);
      ctx.closePath();
      ctx.fill();
    }
  }

  ctx.strokeStyle = '#030812';
  ctx.lineWidth = 5;
  for (let c = 0; c <= cols; c++) {
    ctx.beginPath();
    ctx.moveTo(c * cw, 0);
    ctx.lineTo(c * cw, size);
    ctx.stroke();
  }
  for (let r = 0; r <= rows; r++) {
    ctx.beginPath();
    ctx.moveTo(0, r * ch);
    ctx.lineTo(size, r * ch);
    ctx.stroke();
  }

  const roughC = document.createElement('canvas');
  roughC.width = size;
  roughC.height = size;
  const rctx = roughC.getContext('2d');
  rctx.fillStyle = '#2c2c2c';
  rctx.fillRect(0, 0, size, size);
  rctx.strokeStyle = '#d0d0d0';
  rctx.lineWidth = 6;
  for (let c = 0; c <= cols; c++) {
    rctx.beginPath();
    rctx.moveTo(c * cw, 0);
    rctx.lineTo(c * cw, size);
    rctx.stroke();
  }
  for (let r = 0; r <= rows; r++) {
    rctx.beginPath();
    rctx.moveTo(0, r * ch);
    rctx.lineTo(size, r * ch);
    rctx.stroke();
  }

  const map = new THREE.CanvasTexture(albedoC);
  map.colorSpace = THREE.SRGBColorSpace;
  map.anisotropy = 8;

  const roughnessMap = new THREE.CanvasTexture(roughC);
  roughnessMap.anisotropy = 4;

  return { map, roughnessMap };
}

function createGoldMliBumpTexture() {
  const size = 256;
  const c = document.createElement('canvas');
  c.width = size;
  c.height = size;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#808080';
  ctx.fillRect(0, 0, size, size);

  let seed = 1337;
  const rand = () => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };

  for (let i = 0; i < 420; i++) {
    const x = rand() * size;
    const y = rand() * size;
    const r = 8 + rand() * 24;
    const shade = Math.floor(60 + rand() * 140);
    ctx.fillStyle = `rgba(${shade}, ${shade}, ${shade}, 0.26)`;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + (rand() - 0.5) * r * 2, y + (rand() - 0.5) * r * 2);
    ctx.lineTo(x + (rand() - 0.5) * r * 2, y + (rand() - 0.5) * r * 2);
    ctx.closePath();
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(2, 2);
  return tex;
}

function createTextSprite(text, color = '#e2e8f0', scale = 0.42) {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 72;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);

  ctx.font = '700 30px "SF Mono", Menlo, Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';

  ctx.lineWidth = 7;
  ctx.strokeStyle = 'rgba(3, 8, 20, 0.88)';
  ctx.strokeText(text, c.width / 2, c.height / 2);

  ctx.fillStyle = color;
  ctx.fillText(text, c.width / 2, c.height / 2);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.SpriteMaterial({
    map: tex,
    transparent: true,
    depthTest: false,
    depthWrite: false,
  });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(scale * (256 / 72), scale, 1);
  sprite.renderOrder = 25;
  sprite.userData._canvas = c;
  sprite.userData._text = text;
  sprite.userData._color = color;
  return sprite;
}

function updateTextSprite(sprite, text, color) {
  if (!sprite || (sprite.userData._text === text && sprite.userData._color === color)) return;
  const c = sprite.userData._canvas;
  if (!c) return;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);
  ctx.font = '700 30px "SF Mono", Menlo, Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 7;
  ctx.strokeStyle = 'rgba(3, 8, 20, 0.90)';
  ctx.strokeText(text, c.width / 2, c.height / 2);
  ctx.fillStyle = color;
  ctx.fillText(text, c.width / 2, c.height / 2);
  sprite.userData._text = text;
  sprite.userData._color = color;
  if (sprite.material?.map) {
    sprite.material.map.needsUpdate = true;
  }
}

function createGlowTexture(innerColor, outerColor) {
  const size = 128;
  const c = document.createElement('canvas');
  c.width = size;
  c.height = size;
  const ctx = c.getContext('2d');
  const g = ctx.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  g.addColorStop(0.0, innerColor);
  g.addColorStop(0.32, outerColor);
  g.addColorStop(1.0, 'rgba(0, 0, 0, 0)');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

// ============================================================================
// Custom GLSL Shaders: Earth Day/Night + Ocean Specular + Atmospheric Fresnel
// ============================================================================
function createEarthSurfaceMaterial(dayMap, specMap, sunDir) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uDayMap: { value: dayMap },
      uSpecMap: { value: specMap },
      uSunDir: { value: sunDir.clone().normalize() },
    },
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      varying vec3 vWorldNormal;
      varying vec3 vWorldPos;
      void main() {
        vUv = uv;
        vec4 worldPos = modelMatrix * vec4(position, 1.0);
        vWorldPos = worldPos.xyz;
        vWorldNormal = normalize(mat3(modelMatrix) * normal);
        gl_Position = projectionMatrix * viewMatrix * worldPos;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform sampler2D uDayMap;
      uniform sampler2D uSpecMap;
      uniform vec3 uSunDir;

      varying vec2 vUv;
      varying vec3 vWorldNormal;
      varying vec3 vWorldPos;

      float hash21(vec2 p) {
        p = fract(p * vec2(123.34, 456.21));
        p += dot(p, p + 45.32);
        return fract(p.x * p.y);
      }

      void main() {
        vec3 N = normalize(vWorldNormal);
        vec3 L = normalize(uSunDir);
        vec3 V = normalize(cameraPosition - vWorldPos);

        vec3 albedo = texture2D(uDayMap, vUv).rgb;
        float oceanMask = smoothstep(0.35, 0.70, texture2D(uSpecMap, vUv).r);

        float NdotL = dot(N, L);
        float dayBlend = smoothstep(-0.14, 0.22, NdotL);
        float diff = NdotL > 0.0 ? pow(max(0.0001, NdotL), 0.76) : 0.0;

        vec3 dayColor = albedo * (0.14 + 1.04 * diff);
        vec3 nightBase = albedo * vec3(0.09, 0.14, 0.25);

        float latAbs = abs(vUv.y - 0.5) * 2.0;
        float cityMask = (1.0 - oceanMask) * smoothstep(0.72, 0.22, latAbs);
        vec2 cell = floor(vUv * vec2(320.0, 160.0));
        float spark = smoothstep(0.92, 0.99, hash21(cell)) * cityMask;
        float nightWeight = 1.0 - smoothstep(-0.22, 0.04, NdotL);
        vec3 nightColor = nightBase + vec3(1.0, 0.76, 0.38) * spark * nightWeight * 0.55;

        vec3 color = mix(nightColor, dayColor, dayBlend);

        float tw = (NdotL + 0.015) / 0.115;
        float twilight = exp(-tw * tw);
        color += vec3(0.96, 0.42, 0.14) * twilight * 0.22;

        vec3 H = normalize(L + V);
        float NdotH = max(0.0, dot(N, H));
        float spec = (NdotH > 0.0 ? pow(max(0.0001, NdotH), 46.0) : 0.0) * oceanMask * smoothstep(-0.02, 0.24, NdotL);
        color += vec3(1.0, 0.96, 0.88) * spec * 0.72;

        float fresBase = clamp(1.0 - max(0.0, dot(N, V)), 0.0001, 1.0);
        float fresnel = pow(fresBase, 3.2);
        vec3 atmoTint = mix(vec3(0.10, 0.28, 0.65), vec3(0.28, 0.68, 1.0), dayBlend);
        color += atmoTint * fresnel * (0.18 + 0.68 * dayBlend);

        gl_FragColor = vec4(color, 1.0);
      }
    `,
  });
}

function createAtmosphereHaloMaterial(sunDir) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uSunDir: { value: sunDir.clone().normalize() },
    },
    side: THREE.BackSide,
    blending: THREE.AdditiveBlending,
    transparent: true,
    depthWrite: false,
    vertexShader: /* glsl */ `
      varying vec3 vWorldNormal;
      varying vec3 vWorldPos;
      void main() {
        vec4 worldPos = modelMatrix * vec4(position, 1.0);
        vWorldPos = worldPos.xyz;
        vWorldNormal = normalize(mat3(modelMatrix) * normal);
        gl_Position = projectionMatrix * viewMatrix * worldPos;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uSunDir;
      varying vec3 vWorldNormal;
      varying vec3 vWorldPos;
      void main() {
        vec3 N = normalize(vWorldNormal);
        vec3 V = normalize(cameraPosition - vWorldPos);
        vec3 L = normalize(uSunDir);

        float mu = clamp(dot(-N, V), 0.0, 1.0);
        float rim = mu > 0.0 ? pow(max(0.0001, clamp(mu * 2.75, 0.0, 1.0)), 2.8) : 0.0;
        float NdotL = dot(N, L);
        float sunTerm = smoothstep(-0.32, 0.42, NdotL);
        float tw = (NdotL + 0.04) / 0.22;
        float twilight = exp(-tw * tw);

        vec3 dayAtmo = vec3(0.22, 0.64, 1.0);
        vec3 nightAtmo = vec3(0.08, 0.22, 0.52);
        vec3 col = mix(nightAtmo, dayAtmo, sunTerm) + vec3(0.85, 0.40, 0.16) * twilight * 0.24;
        float alpha = rim * (0.20 + 0.78 * sunTerm);
        gl_FragColor = vec4(col * alpha, alpha);
      }
    `,
  });
}

function createFovConeMaterial(colorHex = 0x22d3ee, opacity = 0.34) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uColor: { value: new THREE.Color(colorHex) },
      uOpacity: { value: opacity },
    },
    side: THREE.DoubleSide,
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      varying vec3 vNormalView;
      varying vec3 vViewPos;
      void main() {
        vUv = uv;
        vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
        vViewPos = -mvPos.xyz;
        vNormalView = normalize(normalMatrix * normal);
        gl_Position = projectionMatrix * mvPos;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uColor;
      uniform float uOpacity;
      varying vec2 vUv;
      varying vec3 vNormalView;
      varying vec3 vViewPos;
      void main() {
        float axialFade = smoothstep(0.0, 0.85, vUv.y);
        vec3 N = normalize(vNormalView);
        vec3 V = normalize(vViewPos);
        float edgeBase = clamp(1.0 - abs(dot(N, V)), 0.0001, 1.0);
        float edge = 0.45 + 0.55 * pow(edgeBase, 1.6);
        float alpha = uOpacity * axialFade * edge;
        gl_FragColor = vec4(uColor, alpha);
      }
    `,
  });
}

function createThrusterPlumeMaterial(coreHex, tipHex, opacity = 0.85) {
  return new THREE.ShaderMaterial({
    uniforms: {
      uColorCore: { value: new THREE.Color(coreHex) },
      uColorTip: { value: new THREE.Color(tipHex) },
      uOpacity: { value: opacity },
      uTime: { value: 0.0 },
      uWaveFreq: { value: 16.0 },
      uPulseAmp: { value: 0.18 },
    },
    side: THREE.DoubleSide,
    transparent: true,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      varying vec3 vNormalView;
      varying vec3 vViewPos;
      void main() {
        vUv = uv;
        vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
        vViewPos = -mvPos.xyz;
        vNormalView = normalize(normalMatrix * normal);
        gl_Position = projectionMatrix * mvPos;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uColorCore;
      uniform vec3 uColorTip;
      uniform float uOpacity;
      uniform float uTime;
      uniform float uWaveFreq;
      uniform float uPulseAmp;

      varying vec2 vUv;
      varying vec3 vNormalView;
      varying vec3 vViewPos;

      void main() {
        float t = clamp(vUv.y, 0.0, 1.0);
        float axialFade = smoothstep(0.0, 0.07, t) * pow(max(0.0001, 1.0 - t), 1.55);
        float machWave = 1.0 + uPulseAmp * sin(t * uWaveFreq - uTime * 30.0) * (1.0 - t);
        vec3 N = normalize(vNormalView);
        vec3 V = normalize(vViewPos);
        float centerSoft = pow(clamp(abs(dot(N, V)), 0.001, 1.0), 0.72);
        vec3 col = mix(uColorCore, uColorTip, smoothstep(0.04, 0.78, t));
        float alpha = clamp(uOpacity * axialFade * centerSoft * machWave, 0.0, 1.0);
        gl_FragColor = vec4(col * alpha * 1.45, alpha);
      }
    `,
  });
}

// ============================================================================
// 3,000-Star Multi-Color Deep-Space Skybox
// ============================================================================
function createStarfield(radius = 180, count = 3000) {
  const positions = new Float32Array(count * 3);
  const colors = new Float32Array(count * 3);
  const sizes = new Float32Array(count);

  let seed = 424242;
  const rand = () => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };

  const palette = [
    new THREE.Color('#9ec5ff'),
    new THREE.Color('#d8e8ff'),
    new THREE.Color('#ffffff'),
    new THREE.Color('#fff5dc'),
    new THREE.Color('#ffd49e'),
    new THREE.Color('#ffb885'),
  ];

  for (let i = 0; i < count; i++) {
    const u = rand();
    const v = rand();
    const theta = 2 * Math.PI * u;
    const phi = Math.acos(2 * v - 1);
    const r = radius * (0.88 + 0.14 * rand());

    positions[i * 3] = r * Math.sin(phi) * Math.cos(theta);
    positions[i * 3 + 1] = r * Math.sin(phi) * Math.sin(theta);
    positions[i * 3 + 2] = r * Math.cos(phi);

    const col = palette[Math.floor(rand() * palette.length)];
    const bright = 0.45 + 0.55 * Math.pow(rand(), 1.8);
    colors[i * 3] = col.r * bright;
    colors[i * 3 + 1] = col.g * bright;
    colors[i * 3 + 2] = col.b * bright;

    sizes[i] = 1.1 + Math.pow(rand(), 4.0) * 3.4;
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geo.setAttribute('aSize', new THREE.BufferAttribute(sizes, 1));

  const mat = new THREE.ShaderMaterial({
    transparent: true,
    depthWrite: false,
    vertexColors: true,
    blending: THREE.AdditiveBlending,
    vertexShader: /* glsl */ `
      attribute float aSize;
      varying vec3 vColor;
      void main() {
        vColor = color;
        vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
        gl_PointSize = aSize * clamp(190.0 / max(1.0, -mvPosition.z), 0.9, 3.2);
        gl_Position = projectionMatrix * mvPosition;
      }
    `,
    fragmentShader: /* glsl */ `
      varying vec3 vColor;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        float d = length(c) * 2.0;
        if (d > 1.0) discard;
        float glow = exp(-d * d * 4.5);
        gl_FragColor = vec4(vColor, glow);
      }
    `,
  });

  const points = new THREE.Points(geo, mat);
  points.frustumCulled = false;
  return points;
}

// ============================================================================
// Detailed Procedural PBR 1U / 3U / 6U CubeSat Rig + Zero-Leak Disposer
// ============================================================================
function normalizeSatClass(satClass) {
  const c = String(satClass || '1U').toUpperCase().trim();
  if (c === '3U' || c === '6U') return c;
  return '1U';
}

function getSatClassDimensions(satClass) {
  const cls = normalizeSatClass(satClass);
  if (cls === '3U') {
    // 1x1x3 Earth-observation bus elongated along Z_B
    return {
      cls: '3U',
      hx: 0.39,
      hy: 0.39,
      hz: 1.17,
      wingX: 0.68,
      wingY: 1.66,
      wingGap: 0.055,
      zTipDist: 1.78,
      eciScale: 0.165,
      wireBox: [0.86, 0.86, 2.44],
      wireWing: [0.74, 1.72, 0.08],
      wireWingY: 1.28,
      wireBore: [1.22, 2.02],
    };
  }
  if (cls === '6U') {
    // 2x1x3 wide bus (wide X_B, slim Y_B, elongated Z_B)
    return {
      cls: '6U',
      hx: 0.68,
      hy: 0.34,
      hz: 1.02,
      wingX: 1.24,
      wingY: 1.72,
      wingGap: 0.055,
      zTipDist: 1.66,
      eciScale: 0.155,
      wireBox: [1.44, 0.76, 2.14],
      wireWing: [1.30, 1.78, 0.08],
      wireWingY: 1.26,
      wireBore: [1.07, 1.90],
    };
  }
  // Standard 1U (1x1x1)
  return {
    cls: '1U',
    hx: 0.486,
    hy: 0.486,
    hz: 0.486,
    wingX: 0.78,
    wingY: 1.06,
    wingGap: 0.034,
    zTipDist: 1.48,
    eciScale: 0.185,
    wireBox: [1.09, 1.09, 1.09],
    wireWing: [0.84, 1.12, 0.08],
    wireWingY: 1.09,
    wireBore: [0.545, 1.45],
  };
}

function disposeGroupResources(root, preserveTextures = null) {
  if (!root) return;
  const geos = new Set();
  const mats = new Set();
  const texs = new Set();

  root.traverse((obj) => {
    if (obj.geometry) geos.add(obj.geometry);
    if (obj.material) {
      const list = Array.isArray(obj.material) ? obj.material : [obj.material];
      for (const m of list) {
        if (!m) continue;
        mats.add(m);
        for (const prop of ['map', 'roughnessMap', 'bumpMap', 'normalMap', 'emissiveMap']) {
          const t = m[prop];
          if (t && (!preserveTextures || !preserveTextures.has(t))) {
            texs.add(t);
          }
        }
      }
    }
  });

  for (const g of geos) g.dispose();
  for (const t of texs) t.dispose();
  for (const m of mats) m.dispose();
}

function getSharedTexturesSet() {
  const s = new Set();
  if (state.sharedAssets) {
    if (state.sharedAssets.solar?.map) s.add(state.sharedAssets.solar.map);
    if (state.sharedAssets.solar?.roughnessMap) s.add(state.sharedAssets.solar.roughnessMap);
    if (state.sharedAssets.mliBump) s.add(state.sharedAssets.mliBump);
    if (state.sharedAssets.thrusterGlowChem) s.add(state.sharedAssets.thrusterGlowChem);
    if (state.sharedAssets.thrusterGlowIon) s.add(state.sharedAssets.thrusterGlowIon);
  }
  return s;
}

function createCubeSatRig(sharedAssets, options = {}) {
  const {
    includeBodyAxes = true,
    includeFovCone = true,
    includeStCone = false,
    includeThrusterLight = false,
    plumeBoost = 1.0,
    satClass = '1U',
  } = options;
  const dim = getSatClassDimensions(satClass);
  const { cls, hx, hy, hz, wingX, wingY, wingGap } = dim;
  const root = new THREE.Group();

  const matChassis = new THREE.MeshStandardMaterial({
    color: 0x161f2e,
    metalness: 0.72,
    roughness: 0.44,
  });
  const matRail = new THREE.MeshStandardMaterial({
    color: 0xd9e3f0,
    metalness: 0.92,
    roughness: 0.22,
  });
  const matGoldMli = new THREE.MeshStandardMaterial({
    color: 0xf0bc2e,
    metalness: 0.94,
    roughness: 0.27,
    bumpMap: sharedAssets.mliBump,
    bumpScale: 0.016,
  });
  const matSolar = new THREE.MeshStandardMaterial({
    map: sharedAssets.solar.map,
    roughnessMap: sharedAssets.solar.roughnessMap,
    metalness: 0.35,
    roughness: 0.22,
  });
  const matSolarBack = new THREE.MeshStandardMaterial({
    color: 0x1a2436,
    metalness: 0.65,
    roughness: 0.45,
  });
  const matBarrel = new THREE.MeshStandardMaterial({
    color: 0x121824,
    metalness: 0.86,
    roughness: 0.28,
  });
  const matLens = new THREE.MeshPhysicalMaterial({
    color: 0x1888d8,
    emissive: 0x062542,
    emissiveIntensity: 0.65,
    metalness: 0.15,
    roughness: 0.06,
    clearcoat: 1.0,
    clearcoatRoughness: 0.05,
  });
  const matCopper = new THREE.MeshStandardMaterial({
    color: 0xd97b42,
    metalness: 0.92,
    roughness: 0.24,
  });
  const matSteel = new THREE.MeshStandardMaterial({
    color: 0x9fb3cc,
    metalness: 0.88,
    roughness: 0.26,
  });
  const matDssGlass = new THREE.MeshPhysicalMaterial({
    color: 0x0c1b36,
    emissive: 0x0a2540,
    metalness: 0.2,
    roughness: 0.08,
    clearcoat: 1.0,
  });

  // 1) Core dark anodized chassis
  root.add(new THREE.Mesh(new THREE.BoxGeometry(hx * 1.88, hy * 1.88, hz * 1.92), matChassis));

  // 2) 12 Brushed Silver Aluminum Corner Structural Rails (+ bay dividers for 3U/6U)
  const rw = cls === '1U' ? 0.058 : 0.050;
  const rxPos = hx - rw / 2;
  const ryPos = hy - rw / 2;
  const rzPos = hz - rw / 2;
  const railGeoZ = new THREE.BoxGeometry(rw, rw, 2 * hz);
  const railGeoX = new THREE.BoxGeometry(2 * hx, rw, rw);
  const railGeoY = new THREE.BoxGeometry(rw, 2 * hy, rw);

  for (const s1 of [-1, 1]) {
    for (const s2 of [-1, 1]) {
      const rz = new THREE.Mesh(railGeoZ, matRail);
      rz.position.set(s1 * rxPos, s2 * ryPos, 0);
      root.add(rz);

      const rx = new THREE.Mesh(railGeoX, matRail);
      rx.position.set(0, s1 * ryPos, s2 * rzPos);
      root.add(rx);

      const ry = new THREE.Mesh(railGeoY, matRail);
      ry.position.set(s1 * rxPos, 0, s2 * rzPos);
      root.add(ry);
    }
  }

  // Intermediate structural bay ribs for 3U & 6U
  if (cls === '3U' || cls === '6U') {
    const zDivs = [-hz / 3, hz / 3];
    const ribXGeo = new THREE.BoxGeometry(2 * hx, rw * 0.72, rw * 0.72);
    const ribYGeo = new THREE.BoxGeometry(rw * 0.72, 2 * hy, rw * 0.72);
    for (const zd of zDivs) {
      for (const s of [-1, 1]) {
        const rx = new THREE.Mesh(ribXGeo, matRail);
        rx.position.set(0, s * ryPos, zd);
        root.add(rx);

        const ry = new THREE.Mesh(ribYGeo, matRail);
        ry.position.set(s * rxPos, 0, zd);
        root.add(ry);
      }
    }
  }
  if (cls === '6U') {
    // Center bulkhead rib dividing 2x3 modular bays along X = 0
    const midZGeo = new THREE.BoxGeometry(rw * 0.78, rw * 0.78, 2 * hz);
    for (const sy of [-1, 1]) {
      const mz = new THREE.Mesh(midZGeo, matRail);
      mz.position.set(0, sy * ryPos, 0);
      root.add(mz);
    }
  }

  // 3) Gold Kapton MLI Thermal Blanket Recessed Panels
  const mliT = 0.016;
  const padX = Math.max(0.18, 2 * hx - rw * 2.4);
  const padY = Math.max(0.18, 2 * hy - rw * 2.4);
  const padZ = Math.max(0.18, 2 * hz - rw * 2.4);
  const mliSpecs = [
    { size: [mliT, padY, padZ], pos: [-(hx - 0.024), 0, 0] },
    { size: [mliT, padY, padZ * 0.56], pos: [hx - 0.024, 0, -padZ * 0.20] },
    { size: [padX, padY, mliT], pos: [0, 0, hz - 0.024] },
    { size: [padX, padY, mliT], pos: [0, 0, -(hz - 0.024)] },
    { size: [padX, mliT, padZ], pos: [0, hy - 0.024, 0] },
    { size: [padX, mliT, padZ], pos: [0, -(hy - 0.024), 0] },
  ];
  for (const s of mliSpecs) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(...s.size), matGoldMli);
    m.position.set(...s.pos);
    root.add(m);
  }

  // 4) Deployable Dual Solar Wings (+/- Y_B)
  const wingMats = [matRail, matRail, matRail, matRail, matSolar, matSolar];
  const wingGeo = new THREE.BoxGeometry(wingX, wingY, 0.044);
  const wingCenterY = hy + wingGap + wingY / 2;
  const wingTipY = hy + wingGap + wingY + 0.026;
  const hingeXs = cls === '6U' ? [-0.46, 0, 0.46] : [-wingX * 0.30, wingX * 0.30];

  for (const sy of [-1, 1]) {
    const wing = new THREE.Mesh(wingGeo, wingMats);
    wing.position.set(0, sy * wingCenterY, 0);
    root.add(wing);

    const rib = new THREE.Mesh(new THREE.BoxGeometry(0.032, wingY, 0.052), matSolarBack);
    rib.position.set(0, sy * wingCenterY, 0);
    root.add(rib);

    // Multi-segment cross ribs for 3U (triple-cell) and 6U (wide dual arrays)
    if (cls === '3U' || cls === '6U') {
      const segCount = 3;
      for (let si = 1; si < segCount; si++) {
        const yOff = hy + wingGap + (wingY * si) / segCount;
        const xRib = new THREE.Mesh(new THREE.BoxGeometry(wingX + 0.015, 0.036, 0.054), matRail);
        xRib.position.set(0, sy * yOff, 0);
        root.add(xRib);
      }
      if (cls === '6U') {
        for (const bx of [-0.36, 0.36]) {
          const boom = new THREE.Mesh(new THREE.BoxGeometry(0.026, wingY, 0.052), matSolarBack);
          boom.position.set(bx, sy * wingCenterY, 0);
          root.add(boom);
        }
      }
    }

    for (const hxPos of hingeXs) {
      const hinge = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.11, 0.075), matGoldMli);
      hinge.position.set(hxPos, sy * (hy + 0.018), 0);
      root.add(hinge);
    }

    const tip = new THREE.Mesh(new THREE.BoxGeometry(wingX + 0.02, 0.048, 0.056), matGoldMli);
    tip.position.set(0, sy * wingTipY, 0);
    root.add(tip);
  }

  // 5) Nadir Optical Payload Telescope(s) on +Z_B
  let fovOriginZ = hz + 0.295;
  if (cls === '6U') {
    // 6U Twin Side-by-Side Optical Payload Bench
    const bench = new THREE.Mesh(new THREE.BoxGeometry(1.06, 0.48, 0.07), matChassis);
    bench.position.set(0, 0, hz + 0.035);
    root.add(bench);

    const optSpecs = [
      { x: -0.28, rTop: 0.22, rBot: 0.18, len: 0.34 },
      { x: 0.28, rTop: 0.17, rBot: 0.14, len: 0.28 },
    ];
    for (const op of optSpecs) {
      const barrel = new THREE.Mesh(new THREE.CylinderGeometry(op.rTop, op.rBot, op.len, 28), matBarrel);
      barrel.rotation.x = Math.PI / 2;
      barrel.position.set(op.x, 0, hz + 0.04 + op.len / 2);
      root.add(barrel);

      const bezel = new THREE.Mesh(new THREE.TorusGeometry(op.rTop - 0.012, 0.020, 12, 32), matRail);
      bezel.position.set(op.x, 0, hz + 0.04 + op.len);
      root.add(bezel);

      const lens = new THREE.Mesh(
        new THREE.SphereGeometry(op.rTop * 0.84, 24, 16, 0, Math.PI * 2, 0, Math.PI * 0.42),
        matLens
      );
      lens.rotation.x = Math.PI / 2;
      lens.position.set(op.x, 0, hz + 0.04 + op.len * 0.74);
      root.add(lens);
    }
    fovOriginZ = hz + 0.38;
  } else {
    // 1U Standard or 3U Enlarged Earth-Observation Optical Telescope
    const rTop = cls === '3U' ? 0.30 : 0.24;
    const rBot = cls === '3U' ? 0.24 : 0.18;
    const bLen = cls === '3U' ? 0.40 : 0.32;

    const barrel = new THREE.Mesh(new THREE.CylinderGeometry(rTop, rBot, bLen, 28), matBarrel);
    barrel.rotation.x = Math.PI / 2;
    barrel.position.set(0, 0, hz + bLen * 0.44);
    root.add(barrel);

    const bezelRing = new THREE.Mesh(new THREE.TorusGeometry(rTop - 0.015, 0.022, 12, 32), matRail);
    bezelRing.position.set(0, 0, hz + bLen * 0.92);
    root.add(bezelRing);

    const lens = new THREE.Mesh(
      new THREE.SphereGeometry(rTop * 0.82, 24, 16, 0, Math.PI * 2, 0, Math.PI * 0.42),
      matLens
    );
    lens.rotation.x = Math.PI / 2;
    lens.position.set(0, 0, hz + bLen * 0.62);
    root.add(lens);
    fovOriginZ = hz + bLen * 0.92;
  }

  // Translucent Glowing Cyan Nadir FOV Cone (+Z_B)
  let fovCone = null;
  if (includeFovCone) {
    const fovR0 = cls === '6U' ? 0.32 : cls === '3U' ? 0.27 : 0.21;
    const fovR1 = cls === '6U' ? 0.82 : cls === '3U' ? 0.76 : 0.68;
    const fovLen = 1.24;
    const fovGeo = new THREE.CylinderGeometry(fovR0, fovR1, fovLen, 36, 1, true);
    const fovMat = createFovConeMaterial(0x22d3ee, 0.34);
    fovCone = new THREE.Mesh(fovGeo, fovMat);
    fovCone.rotation.x = -Math.PI / 2;
    fovCone.position.set(0, 0, fovOriginZ + fovLen / 2);
    fovCone.renderOrder = 10;
    root.add(fovCone);
  }

  // 5b) Zenith Star Tracker (-Z_B) Baffle & Glowing Boresight Frustum (Twin on 6U)
  let stCone = null;
  let stConeMat = null;
  let stLensMat = null;
  if (includeStCone) {
    const stX = cls === '6U' ? -0.36 : cls === '3U' ? -0.18 : -0.22;
    const stY = cls === '6U' ? -0.14 : cls === '3U' ? -0.18 : -0.22;
    const stZ = -(hz + 0.045);

    const stBaffle = new THREE.Mesh(new THREE.CylinderGeometry(0.088, 0.068, 0.13, 20), matBarrel);
    stBaffle.rotation.x = -Math.PI / 2;
    stBaffle.position.set(stX, stY, stZ);
    root.add(stBaffle);

    stLensMat = new THREE.MeshStandardMaterial({
      color: 0x34d399,
      emissive: 0x10b981,
      emissiveIntensity: 0.9,
      metalness: 0.2,
      roughness: 0.15,
    });
    const stLens = new THREE.Mesh(new THREE.CircleGeometry(0.064, 20), stLensMat);
    stLens.rotation.y = Math.PI; // face -Z_B
    stLens.position.set(stX, stY, stZ - 0.067);
    root.add(stLens);

    // Redundant secondary star-tracker baffle on 6U (+X side)
    if (cls === '6U') {
      const stBaffle2 = new THREE.Mesh(new THREE.CylinderGeometry(0.088, 0.068, 0.13, 20), matBarrel);
      stBaffle2.rotation.x = -Math.PI / 2;
      stBaffle2.position.set(-stX, stY, stZ);
      root.add(stBaffle2);

      const stLens2 = new THREE.Mesh(new THREE.CircleGeometry(0.064, 20), stLensMat);
      stLens2.rotation.y = Math.PI;
      stLens2.position.set(-stX, stY, stZ - 0.067);
      root.add(stLens2);
    }

    const stLen = 1.05;
    const stGeo = new THREE.CylinderGeometry(0.078, 0.42, stLen, 32, 1, true);
    stConeMat = createFovConeMaterial(0x34d399, 0.30);
    stCone = new THREE.Mesh(stGeo, stConeMat);
    stCone.rotation.x = Math.PI / 2;
    stCone.position.set(stX, stY, stZ - 0.065 - stLen / 2);
    stCone.renderOrder = 10;
    root.add(stCone);
  }

  // 6) Digital Sun Sensor (DSS) Gold Bezel + Photodiode Aperture on +X_B
  const dssZ = cls === '1U' ? 0.19 : hz * 0.45;
  const dssBezel = new THREE.Mesh(new THREE.BoxGeometry(0.056, 0.26, 0.28), matGoldMli);
  dssBezel.position.set(hx - 0.008, 0, dssZ);
  root.add(dssBezel);

  const dssGlass = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.18, 0.19), matDssGlass);
  dssGlass.position.set(hx + 0.018, 0, dssZ);
  root.add(dssGlass);

  // 6b) Phase 7: Machined Gunmetal Rocket Bell Nozzle + Dual-Layer Animated Exhaust Plume on -X_B
  const nz = cls === '6U' ? 1.16 : cls === '3U' ? 1.08 : 1.0;
  const matGunmetal = new THREE.MeshStandardMaterial({
    color: 0x303b4d,
    metalness: 0.90,
    roughness: 0.26,
  });
  const matNozzleRing = new THREE.MeshStandardMaterial({
    color: 0x64748b,
    metalness: 0.92,
    roughness: 0.22,
  });
  const thrusterThroatMat = new THREE.MeshStandardMaterial({
    color: 0x111827,
    emissive: 0xff8c2b,
    emissiveIntensity: 0.04,
    metalness: 0.4,
    roughness: 0.35,
  });

  const nozzleGroup = new THREE.Group();
  nozzleGroup.position.set(-hx, 0, 0);
  // Rotate +Y local axis onto -X_B (rotation.z = +PI/2 maps (0,1,0) -> (-1,0,0))
  nozzleGroup.rotation.z = Math.PI / 2;

  // Mounting flange flush with -X_B face
  const flange = new THREE.Mesh(
    new THREE.CylinderGeometry(0.118 * nz, 0.132 * nz, 0.044, 24),
    matNozzleRing
  );
  flange.position.y = 0.020;
  nozzleGroup.add(flange);

  // Converging throat neck
  const throatNeck = new THREE.Mesh(
    new THREE.CylinderGeometry(0.062 * nz, 0.088 * nz, 0.048, 22),
    matGunmetal
  );
  throatNeck.position.y = 0.062;
  nozzleGroup.add(throatNeck);

  // Parabolic De Laval bell nozzle via LatheGeometry
  const bellLen = 0.195 * nz;
  const bellPts = [
    new THREE.Vector2(0.056 * nz, 0.0),
    new THREE.Vector2(0.068 * nz, bellLen * 0.18),
    new THREE.Vector2(0.092 * nz, bellLen * 0.44),
    new THREE.Vector2(0.115 * nz, bellLen * 0.72),
    new THREE.Vector2(0.132 * nz, bellLen),
    new THREE.Vector2(0.118 * nz, bellLen),
    new THREE.Vector2(0.098 * nz, bellLen * 0.68),
    new THREE.Vector2(0.052 * nz, bellLen * 0.08),
  ];
  const bellMesh = new THREE.Mesh(new THREE.LatheGeometry(bellPts, 28), matGunmetal);
  bellMesh.position.y = 0.082;
  nozzleGroup.add(bellMesh);

  // Two machined external cooling / stiffening bands on the bell
  for (const frac of [0.38, 0.76]) {
    const rBand = (0.068 + 0.064 * Math.pow(frac, 0.72)) * nz;
    const band = new THREE.Mesh(new THREE.TorusGeometry(rBand, 0.009 * nz, 10, 28), matNozzleRing);
    band.rotation.x = Math.PI / 2;
    band.position.y = 0.082 + bellLen * frac;
    nozzleGroup.add(band);
  }

  // Glowing inner combustion chamber / ion grid disc inside throat
  const throatDisc = new THREE.Mesh(new THREE.CircleGeometry(0.062 * nz, 22), thrusterThroatMat);
  throatDisc.rotation.x = -Math.PI / 2;
  throatDisc.position.y = 0.112;
  nozzleGroup.add(throatDisc);

  // Dual-layer Animated 3D Exhaust Plume (starts at nozzle exit plane)
  const nozzleExitY = 0.082 + bellLen;
  const plumeGroup = new THREE.Group();
  plumeGroup.position.y = nozzleExitY - 0.015;
  plumeGroup.visible = false;

  const innerGeo = new THREE.CylinderGeometry(0.135, 0.068, 1.0, 28, 10, true);
  innerGeo.translate(0, 0.5, 0);
  const innerMat = createThrusterPlumeMaterial(0xfffbe6, 0xfbbf24, 0.90);
  const innerMesh = new THREE.Mesh(innerGeo, innerMat);
  innerMesh.renderOrder = 14;
  plumeGroup.add(innerMesh);

  const outerGeo = new THREE.CylinderGeometry(0.32, 0.118, 1.0, 28, 10, true);
  outerGeo.translate(0, 0.5, 0);
  const outerMat = createThrusterPlumeMaterial(0xfb923c, 0xea580c, 0.56);
  const outerMesh = new THREE.Mesh(outerGeo, outerMat);
  outerMesh.renderOrder = 13;
  plumeGroup.add(outerMesh);

  const glowSpriteMat = new THREE.SpriteMaterial({
    map: sharedAssets.thrusterGlowChem || null,
    blending: THREE.AdditiveBlending,
    transparent: true,
    depthWrite: false,
    opacity: 0.92,
  });
  const glowSprite = new THREE.Sprite(glowSpriteMat);
  glowSprite.position.set(0, 0.08, 0);
  glowSprite.scale.set(0.85 * nz, 0.85 * nz, 1);
  glowSprite.renderOrder = 15;
  plumeGroup.add(glowSprite);

  nozzleGroup.add(plumeGroup);

  let thrusterLight = null;
  if (includeThrusterLight) {
    thrusterLight = new THREE.PointLight(0xff8c2b, 0.0, 5.2, 1.6);
    thrusterLight.position.set(0, nozzleExitY + 0.32, 0);
    nozzleGroup.add(thrusterLight);
  }

  root.add(nozzleGroup);

  const thruster = {
    nozzleGroup,
    plumeGroup,
    innerMesh,
    outerMesh,
    innerMat,
    outerMat,
    glowSprite,
    throatMat: thrusterThroatMat,
    light: thrusterLight,
    nz,
    plumeBoost,
    lastMode: '',
  };

  // 7) 3 Orthogonal Copper/Steel Reaction Wheel Flywheel Assemblies on -Z_B Deck
  const rwScale = cls === '6U' ? 1.18 : cls === '3U' ? 1.05 : 1.0;
  const rwMeshes = [];
  const rwConfigs = [
    { pos: [0.0, 0.0, -(hz + 0.036)], rot: [Math.PI / 2, 0, 0], r: 0.165 * rwScale, h: 0.058 },
    { pos: [0.22 * rwScale, 0.0, -(hz + 0.074)], rot: [0, 0, Math.PI / 2], r: 0.115 * rwScale, h: 0.048 },
    { pos: [0.0, 0.20 * rwScale, -(hz + 0.074)], rot: [0, 0, 0], r: 0.115 * rwScale, h: 0.048 },
  ];
  for (const cfg of rwConfigs) {
    const rwGrp = new THREE.Group();
    rwGrp.position.set(...cfg.pos);
    rwGrp.rotation.set(...cfg.rot);

    const rim = new THREE.Mesh(new THREE.CylinderGeometry(cfg.r, cfg.r, cfg.h, 24), matCopper);
    const hub = new THREE.Mesh(
      new THREE.CylinderGeometry(cfg.r * 0.42, cfg.r * 0.42, cfg.h * 1.18, 16),
      matSteel
    );
    rwGrp.add(rim, hub);
    root.add(rwGrp);
    rwMeshes.push(rwGrp);
  }

  // 8) 4 Canted Metallic UHF Whip Antennas extending from -Z_B corners
  const antX = hx * 0.90;
  const antY = hy * 0.90;
  const antCorners = [
    [antX, antY],
    [-antX, antY],
    [-antX, -antY],
    [antX, -antY],
  ];
  for (const [cx, cy] of antCorners) {
    const p0 = new THREE.Vector3(cx, cy, -(hz - 0.016));
    const p1 = new THREE.Vector3(cx * 1.72, cy * 1.72, -(hz + 0.58));
    const dir = p1.clone().sub(p0);
    const len = dir.length();
    const whip = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.017, len, 8), matSteel);
    whip.position.copy(p0).addScaledVector(dir, 0.5);
    whip.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
    root.add(whip);
  }

  // 9) RGB Body Frame Axes (+X_B red, +Y_B green, +Z_B blue)
  let bodyAxesGroup = null;
  if (includeBodyAxes) {
    bodyAxesGroup = new THREE.Group();
    const axLenX = Math.max(1.48, hx + 1.05);
    const axLenY = Math.max(1.93, wingTipY + 0.42);
    const axLenZ = Math.max(1.66, fovOriginZ + 0.65);
    const xArr = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), axLenX, 0xf87171, 0.22, 0.10);
    const yArr = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), axLenY, 0x4ade80, 0.22, 0.10);
    const zArr = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), axLenZ, 0x60a5fa, 0.22, 0.10);
    bodyAxesGroup.add(xArr, yArr, zArr);

    const lblX = createTextSprite('+Xb', '#fca5a5', 0.26);
    lblX.position.set(axLenX + 0.18, 0, 0);
    const lblY = createTextSprite('+Yb', '#86efac', 0.26);
    lblY.position.set(0, axLenY + 0.18, 0);
    const lblZ = createTextSprite('+Zb', '#93c5fd', 0.26);
    lblZ.position.set(0, 0, axLenZ + 0.18);
    bodyAxesGroup.add(lblX, lblY, lblZ);

    root.add(bodyAxesGroup);
  }

  return { root, fovCone, stCone, stConeMat, stLensMat, rwMeshes, bodyAxesGroup, thruster, satClass: cls };
}

function updateCubeSatThruster(rig, throttle, propType, timeSec) {
  const thr = rig?.thruster;
  if (!thr) return;

  const active = Number.isFinite(throttle) && throttle > 0.01;
  if (!active) {
    thr.plumeGroup.visible = false;
    thr.throatMat.emissiveIntensity = 0.04;
    if (thr.light) thr.light.intensity = 0;
    return;
  }

  const isIon = propType === 'electric';
  const tNorm = Math.max(0.05, Math.min(1.0, throttle));
  const nz = thr.nz;
  const boost = thr.plumeBoost || 1.0;

  thr.plumeGroup.visible = true;
  thr.innerMat.uniforms.uTime.value = timeSec;
  thr.outerMat.uniforms.uTime.value = timeSec;

  if (isIon) {
    // Electric / Ion Mode: sleek narrow luminous cyan-white core + soft violet-blue plasma halo
    const shimmer = 1.0 + 0.035 * Math.sin(timeSec * 62.0) + 0.02 * Math.sin(timeSec * 97.0);
    if (thr.lastMode !== 'electric') {
      thr.innerMat.uniforms.uColorCore.value.setHex(0xe0ffff);
      thr.innerMat.uniforms.uColorTip.value.setHex(0x22d3ee);
      thr.innerMat.uniforms.uWaveFreq.value = 26.0;
      thr.innerMat.uniforms.uPulseAmp.value = 0.08;
      thr.outerMat.uniforms.uColorCore.value.setHex(0x38bdf8);
      thr.outerMat.uniforms.uColorTip.value.setHex(0x6366f1);
      thr.outerMat.uniforms.uWaveFreq.value = 16.0;
      thr.outerMat.uniforms.uPulseAmp.value = 0.08;
      thr.throatMat.emissive.setHex(0x22d3ee);
      if (state.sharedAssets?.thrusterGlowIon) {
        thr.glowSprite.material.map = state.sharedAssets.thrusterGlowIon;
        thr.glowSprite.material.needsUpdate = true;
      }
      if (thr.light) thr.light.color.setHex(0x22d3ee);
      thr.lastMode = 'electric';
    }
    const radScale = 0.60 * nz;
    thr.innerMesh.scale.set(radScale, (2.05 + 0.35 * tNorm) * shimmer * boost, radScale);
    thr.outerMesh.scale.set(radScale * 0.96, (2.55 + 0.40 * tNorm) * shimmer * boost, radScale * 0.96);
    thr.innerMat.uniforms.uOpacity.value = 0.92 * tNorm;
    thr.outerMat.uniforms.uOpacity.value = 0.56 * tNorm;
    const gs = 0.80 * nz * shimmer * Math.min(2.4, boost);
    thr.glowSprite.scale.set(gs, gs, 1);
    thr.glowSprite.material.opacity = 0.88 * tNorm;
    thr.throatMat.emissiveIntensity = 2.6 * tNorm;
    if (thr.light) thr.light.intensity = 2.1 * tNorm * shimmer;
  } else {
    // Chemical Mode: fiery hot white-gold inner core + glowing amber/orange outer plume with flicker
    const flick = 1.0 + 0.095 * Math.sin(timeSec * 47.0) + 0.065 * Math.sin(timeSec * 83.0);
    const flick2 = 1.0 + 0.075 * Math.sin(timeSec * 33.0 + 1.1);
    if (thr.lastMode !== 'chemical') {
      thr.innerMat.uniforms.uColorCore.value.setHex(0xfffbe6);
      thr.innerMat.uniforms.uColorTip.value.setHex(0xfbbf24);
      thr.innerMat.uniforms.uWaveFreq.value = 18.0;
      thr.innerMat.uniforms.uPulseAmp.value = 0.22;
      thr.outerMat.uniforms.uColorCore.value.setHex(0xfb923c);
      thr.outerMat.uniforms.uColorTip.value.setHex(0xea580c);
      thr.outerMat.uniforms.uWaveFreq.value = 12.0;
      thr.outerMat.uniforms.uPulseAmp.value = 0.18;
      thr.throatMat.emissive.setHex(0xff922b);
      if (state.sharedAssets?.thrusterGlowChem) {
        thr.glowSprite.material.map = state.sharedAssets.thrusterGlowChem;
        thr.glowSprite.material.needsUpdate = true;
      }
      if (thr.light) thr.light.color.setHex(0xff8a2a);
      thr.lastMode = 'chemical';
    }
    const radIn = (0.95 + 0.12 * flick) * nz;
    const radOut = (1.08 + 0.14 * flick2) * nz;
    thr.innerMesh.scale.set(radIn, (1.18 + 0.36 * tNorm) * flick * boost, radIn);
    thr.outerMesh.scale.set(radOut, (1.88 + 0.48 * tNorm) * flick2 * boost, radOut);
    thr.innerMat.uniforms.uOpacity.value = Math.min(1.0, 0.90 * tNorm * (0.94 + 0.08 * flick));
    thr.outerMat.uniforms.uOpacity.value = Math.min(0.85, 0.58 * tNorm * (0.92 + 0.10 * flick2));
    const gs = 0.98 * nz * (0.85 + 0.30 * tNorm) * flick * Math.min(2.5, boost);
    thr.glowSprite.scale.set(gs, gs, 1);
    thr.glowSprite.material.opacity = 0.94 * tNorm;
    thr.throatMat.emissiveIntensity = 2.5 * tNorm * flick;
    if (thr.light) thr.light.intensity = (2.6 + 0.65 * flick) * tNorm;
  }
}

function createReferenceWireframeCage(colorHex = 0x34d399, opacity = 0.85, scale = 1.0, satClass = '1U') {
  const dim = getSatClassDimensions(satClass);
  const grp = new THREE.Group();
  const mat = new THREE.LineBasicMaterial({
    color: colorHex,
    transparent: true,
    opacity,
  });

  const boxGeoTmp = new THREE.BoxGeometry(
    dim.wireBox[0] * scale,
    dim.wireBox[1] * scale,
    dim.wireBox[2] * scale
  );
  const boxEdges = new THREE.EdgesGeometry(boxGeoTmp);
  boxGeoTmp.dispose();
  grp.add(new THREE.LineSegments(boxEdges, mat));

  const wingGeoTmp = new THREE.BoxGeometry(
    dim.wireWing[0] * scale,
    dim.wireWing[1] * scale,
    dim.wireWing[2] * scale
  );
  const wingEdges = new THREE.EdgesGeometry(wingGeoTmp);
  wingGeoTmp.dispose();
  for (const sy of [-1, 1]) {
    const wLine = new THREE.LineSegments(wingEdges, mat);
    wLine.position.set(0, sy * dim.wireWingY * scale, 0);
    grp.add(wLine);
  }

  const boreGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, dim.wireBore[0] * scale),
    new THREE.Vector3(0, 0, dim.wireBore[1] * scale),
  ]);
  grp.add(new THREE.Line(boreGeo, mat));

  return { group: grp, material: mat };
}

function morphCubeSatClass(satClass) {
  const cls = normalizeSatClass(satClass);
  const dim = getSatClassDimensions(cls);
  state.zTipDist = dim.zTipDist;

  if (dom.orbitPaneTitle) {
    dom.orbitPaneTitle.textContent = `ORBIT FRAME · ${cls} CUBESAT`;
  }
  if (dom.brandTitle) {
    dom.brandTitle.textContent = `${cls} CUBESAT ADCS`;
  }

  if (cls === state.currentSatClass && objs.cubeSatOrbit) {
    return;
  }

  const preserveTex = getSharedTexturesSet();

  // Preserve current transforms before replacing meshes
  const prevOrbitQ = objs.cubeSatOrbit ? objs.cubeSatOrbit.root.quaternion.clone() : new THREE.Quaternion();
  const prevEciPos = objs.cubeSatEci ? objs.cubeSatEci.root.position.clone() : new THREE.Vector3();
  const prevEciQ = objs.cubeSatEci ? objs.cubeSatEci.root.quaternion.clone() : new THREE.Quaternion();
  const prevRefQ = objs.refCage ? objs.refCage.group.quaternion.clone() : new THREE.Quaternion();
  const prevRefCol = objs.refCage ? objs.refCage.material.color.getHex() : 0x34d399;
  const prevTargetQ = objs.targetCage ? objs.targetCage.group.quaternion.clone() : new THREE.Quaternion();
  const prevTargetVis = objs.targetCage ? objs.targetCage.group.visible : false;

  // Dispose old orbit CubeSat & cages
  if (objs.cubeSatOrbit) {
    sceneOrbit.remove(objs.cubeSatOrbit.root);
    disposeGroupResources(objs.cubeSatOrbit.root, preserveTex);
  }
  if (objs.refCage) {
    sceneOrbit.remove(objs.refCage.group);
    disposeGroupResources(objs.refCage.group);
  }
  if (objs.targetCage) {
    sceneOrbit.remove(objs.targetCage.group);
    disposeGroupResources(objs.targetCage.group);
  }
  if (objs.naiveCage) {
    sceneOrbit.remove(objs.naiveCage.group);
    disposeGroupResources(objs.naiveCage.group);
  }
  if (objs.cubeSatEci) {
    sceneEarth.remove(objs.cubeSatEci.root);
    disposeGroupResources(objs.cubeSatEci.root, preserveTex);
  }

  // Build new morphed CubeSat rigs & reference wireframes
  objs.cubeSatOrbit = createCubeSatRig(state.sharedAssets, {
    includeBodyAxes: true,
    includeFovCone: true,
    includeStCone: true,
    includeThrusterLight: true,
    plumeBoost: 1.0,
    satClass: cls,
  });
  objs.cubeSatOrbit.root.quaternion.copy(prevOrbitQ);
  sceneOrbit.add(objs.cubeSatOrbit.root);

  objs.refCage = createReferenceWireframeCage(prevRefCol, 0.86, 1.0, cls);
  objs.refCage.group.quaternion.copy(prevRefQ);
  sceneOrbit.add(objs.refCage.group);

  objs.targetCage = createReferenceWireframeCage(0x38bdf8, 0.72, 1.045, cls);
  objs.targetCage.group.quaternion.copy(prevTargetQ);
  objs.targetCage.group.visible = prevTargetVis;
  sceneOrbit.add(objs.targetCage.group);

  objs.naiveCage = createReferenceWireframeCage(0xf59e0b, 0.72, 1.02, cls);
  objs.naiveCage.group.visible = false;
  sceneOrbit.add(objs.naiveCage.group);

  objs.cubeSatEci = createCubeSatRig(state.sharedAssets, {
    includeBodyAxes: false,
    includeFovCone: true,
    includeStCone: false,
    includeThrusterLight: false,
    plumeBoost: 3.4,
    satClass: cls,
  });
  objs.cubeSatEci.root.scale.setScalar(dim.eciScale);
  objs.cubeSatEci.root.position.copy(prevEciPos);
  objs.cubeSatEci.root.quaternion.copy(prevEciQ);
  sceneEarth.add(objs.cubeSatEci.root);

  state.currentSatClass = cls;
  state.liveTrail = [];
  state.liveLastTrailT = -1;
  applyLayerVisibility();
}

// ============================================================================
// Thick Glowing 3D Vector Arrow Helper
// ============================================================================
function createVectorArrow(colorHex, labelText, labelColor) {
  const group = new THREE.Group();

  const mat = new THREE.MeshStandardMaterial({
    color: colorHex,
    emissive: colorHex,
    emissiveIntensity: 0.72,
    metalness: 0.25,
    roughness: 0.35,
  });

  const shaftGeo = new THREE.CylinderGeometry(0.026, 0.026, 1.0, 12);
  shaftGeo.translate(0, 0.5, 0);
  const shaft = new THREE.Mesh(shaftGeo, mat);

  const headGeo = new THREE.ConeGeometry(0.082, 0.24, 16);
  headGeo.translate(0, 0.12, 0);
  const head = new THREE.Mesh(headGeo, mat);

  group.add(shaft, head);

  const label = createTextSprite(labelText, labelColor || '#ffffff', 0.30);
  group.add(label);

  const upAxis = new THREE.Vector3(0, 1, 0);
  const dirNorm = new THREE.Vector3();

  function update(vec, length) {
    const mag = vec.length();
    if (mag < 1e-6 || length < 0.08) {
      group.visible = false;
      return;
    }
    group.visible = true;
    dirNorm.copy(vec).divideScalar(mag);

    const headLen = Math.min(0.24, length * 0.32);
    const shaftLen = Math.max(0.05, length - headLen);

    shaft.scale.set(1, shaftLen, 1);
    head.position.set(0, shaftLen, 0);
    head.scale.set(1, headLen / 0.24, 1);

    group.quaternion.setFromUnitVectors(upAxis, dirNorm);
    label.position.set(0, length + 0.22, 0);
  }

  return { group, mat, label, update };
}

// ============================================================================
// Build Scene 1 (Orbit Frame CubeSat Close-Up) & Scene 2 (ECI Earth & LEO)
// ============================================================================
let renderer;
let sceneOrbit, cameraOrbit, controlsOrbit;
let sceneEarth, cameraEarth, controlsEarth;

const objs = {
  cubeSatOrbit: null,
  refCage: null,
  targetCage: null,
  naiveCage: null,
  orbitTriad: null,
  vecBOrb: null,
  vecSunOrb: null,
  vecOmega: null,
  vecMtq: null,
  trailLine: null,
  trailPositions: null,
  trailColors: null,
  sunLightOrbit: null,
  earthshineLightOrbit: null,
  earthBackdropPivot: null,
  earthBackdropSurfMat: null,
  earthBackdropAtmoMat: null,

  earthEcefGroup: null,
  earthSurfMat: null,
  earthAtmoMat: null,
  dipoleGroup: null,
  dipTiltGrp: null,
  dipLabelSprite: null,
  umbraGroup: null,
  umbraAlign: null,
  orbitRingGroup: null,
  liveOrbitalGroup: null,
  oscOrbitLine: null,
  oscOrbitPos: null,
  oscOrbitCol: null,
  apMarkerGroup: null,
  apLabelSprite: null,
  peMarkerGroup: null,
  peLabelSprite: null,
  targetOrbitLine: null,
  targetOrbitPos: null,
  flownTrailLine: null,
  flownTrailPos: null,
  flownTrailCol: null,
  cubeSatEci: null,
  nadirBeam: null,
  swathRing: null,
  satBeacon: null,
  sunFlareGroup: null,
  sunLightEarth: null,
};

function initThree() {
  renderer = new THREE.WebGLRenderer({
    canvas: dom.canvas,
    antialias: true,
    powerPreference: 'high-performance',
    alpha: false,
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  renderer.setScissorTest(true);

  const envMap = createSpaceEnvMap(renderer);
  const sharedAssets = {
    solar: createSolarCellTextures(),
    mliBump: createGoldMliBumpTexture(),
    thrusterGlowChem: createGlowTexture('rgba(255, 250, 224, 1.0)', 'rgba(251, 146, 60, 0.45)'),
    thrusterGlowIon: createGlowTexture('rgba(224, 255, 255, 1.0)', 'rgba(56, 189, 248, 0.48)'),
  };
  state.sharedAssets = sharedAssets;

  // SCENE 1: ORBIT-FRAME CUBESAT CLOSE-UP
  sceneOrbit = new THREE.Scene();
  sceneOrbit.background = new THREE.Color(0x020611);
  sceneOrbit.environment = envMap;

  cameraOrbit = new THREE.PerspectiveCamera(42, 1, 0.1, 450);
  cameraOrbit.up.set(0, 0, -1);
  cameraOrbit.position.set(4.35, -5.05, -2.75);

  controlsOrbit = new OrbitControls(cameraOrbit, dom.paneOrbit);
  controlsOrbit.enableDamping = true;
  controlsOrbit.dampingFactor = 0.065;
  controlsOrbit.minDistance = 2.6;
  controlsOrbit.maxDistance = 15.0;
  controlsOrbit.target.set(0, 0, 0.25);
  controlsOrbit.autoRotateSpeed = 0.65;
  controlsOrbit.update();

  sceneOrbit.add(createStarfield(160, 3000));

  const ambOrbit = new THREE.AmbientLight(0x203558, 0.55);
  sceneOrbit.add(ambOrbit);

  objs.sunLightOrbit = new THREE.DirectionalLight(0xfff8eb, 3.2);
  objs.sunLightOrbit.position.set(8, -6, -5);
  sceneOrbit.add(objs.sunLightOrbit);

  objs.earthshineLightOrbit = new THREE.DirectionalLight(0x4ea8ff, 1.05);
  objs.earthshineLightOrbit.position.set(0, 0, 12);
  sceneOrbit.add(objs.earthshineLightOrbit);

  // Orbit Reference Triad
  objs.orbitTriad = new THREE.Group();
  const triadLen = 2.05;
  const oX = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), triadLen, 0x64748b, 0.16, 0.07);
  const oY = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), triadLen, 0x64748b, 0.16, 0.07);
  const oZ = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), triadLen + 0.18, 0x38bdf8, 0.20, 0.09);
  objs.orbitTriad.add(oX, oY, oZ);

  const ringPts = [];
  for (let i = 0; i <= 72; i++) {
    const a = (i / 72) * Math.PI * 2;
    ringPts.push(new THREE.Vector3(Math.cos(a) * 1.85, Math.sin(a) * 1.85, 0));
  }
  const lvlhRing = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints(ringPts),
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.16 })
  );
  objs.orbitTriad.add(lvlhRing);

  const lXo = createTextSprite('+Xo VEL', '#94a3b8', 0.26);
  lXo.position.set(triadLen + 0.28, 0, 0);
  const lYo = createTextSprite('+Yo -H', '#94a3b8', 0.26);
  lYo.position.set(0, triadLen + 0.26, 0);
  const lZo = createTextSprite('+Zo NADIR', '#38bdf8', 0.28);
  lZo.position.set(0, 0, triadLen + 0.44);
  objs.orbitTriad.add(lXo, lYo, lZo);
  sceneOrbit.add(objs.orbitTriad);

  // Hero 1U CubeSat (includes -Z_B Star Tracker frustum & -X_B thruster nozzle + plume)
  objs.cubeSatOrbit = createCubeSatRig(sharedAssets, {
    includeBodyAxes: true,
    includeFovCone: true,
    includeStCone: true,
    includeThrusterLight: true,
    plumeBoost: 1.0,
  });
  sceneOrbit.add(objs.cubeSatOrbit.root);

  // Primary Reference Wireframe Cage (Emerald MEKF q_hat in Live & M1/M3, Cyan Nadir in M2)
  objs.refCage = createReferenceWireframeCage(0x34d399, 0.86, 1.0);
  sceneOrbit.add(objs.refCage.group);

  // Live Sandbox Target Reference Wireframe Cage (Cyan q_target in Nadir/Custom modes)
  objs.targetCage = createReferenceWireframeCage(0x38bdf8, 0.72, 1.045);
  objs.targetCage.group.visible = false;
  sceneOrbit.add(objs.targetCage.group);

  // Secondary Naive-Filter Drift Cage (Visible ONLY in Replay Mode 3 during active faults)
  objs.naiveCage = createReferenceWireframeCage(0xf59e0b, 0.72, 1.02);
  objs.naiveCage.group.visible = false;
  sceneOrbit.add(objs.naiveCage.group);

  // Fading Boresight (+Z_B) Ribbon Trail
  objs.trailPositions = new Float32Array(TRAIL_SAMPLES * 3);
  objs.trailColors = new Float32Array(TRAIL_SAMPLES * 3);
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute('position', new THREE.BufferAttribute(objs.trailPositions, 3));
  trailGeo.setAttribute('color', new THREE.BufferAttribute(objs.trailColors, 3));
  const trailMat = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.92,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
  });
  objs.trailLine = new THREE.Line(trailGeo, trailMat);
  objs.trailLine.frustumCulled = false;
  sceneOrbit.add(objs.trailLine);

  // Dynamic Telemetry Vectors in Orbit Frame
  objs.vecBOrb = createVectorArrow(0x22d3ee, 'B_orb', '#67e8f9');
  objs.vecSunOrb = createVectorArrow(0xfbbf24, 'SUN', '#fde68a');
  objs.vecOmega = createVectorArrow(0xfb923c, 'ω_bi', '#fdba74');
  objs.vecMtq = createVectorArrow(0xe879f9, 'm_mtq', '#f5d0fe');
  objs.vecOmega.group.visible = false;
  objs.vecMtq.group.visible = false;
  sceneOrbit.add(objs.vecBOrb.group, objs.vecSunOrb.group, objs.vecOmega.group, objs.vecMtq.group);

  // SCENE 2: ECI EARTH & LEO MISSION VIEW
  sceneEarth = new THREE.Scene();
  sceneEarth.background = new THREE.Color(0x020611);
  sceneEarth.environment = envMap;

  cameraEarth = new THREE.PerspectiveCamera(42, 1, 0.1, 600);
  cameraEarth.up.set(0, 0, 1);
  cameraEarth.position.set(14.5, -14.5, 9.2);

  controlsEarth = new OrbitControls(cameraEarth, dom.paneEarth);
  controlsEarth.enableDamping = true;
  controlsEarth.dampingFactor = 0.065;
  controlsEarth.minDistance = 8.4;
  controlsEarth.maxDistance = 58.0;
  controlsEarth.target.set(0, 0, 0);
  controlsEarth.autoRotateSpeed = 0.45;
  controlsEarth.update();

  sceneEarth.add(createStarfield(230, 3000));

  const ambEarth = new THREE.AmbientLight(0x243b64, 0.72);
  sceneEarth.add(ambEarth);

  objs.sunLightEarth = new THREE.DirectionalLight(0xfff8eb, 3.0);
  objs.sunLightEarth.position.set(30, 0, 0);
  sceneEarth.add(objs.sunLightEarth);

  objs.cubeSatEci = createCubeSatRig(sharedAssets, {
    includeBodyAxes: false,
    includeFovCone: true,
    includeStCone: false,
    includeThrusterLight: false,
    plumeBoost: 3.4,
  });
  objs.cubeSatEci.root.scale.setScalar(0.185);
  sceneEarth.add(objs.cubeSatEci.root);

  const beaconMat = new THREE.SpriteMaterial({
    map: createGlowTexture('rgba(165, 243, 252, 0.95)', 'rgba(56, 189, 248, 0.35)'),
    blending: THREE.AdditiveBlending,
    transparent: true,
    depthWrite: false,
  });
  objs.satBeacon = new THREE.Sprite(beaconMat);
  objs.satBeacon.scale.set(0.95, 0.95, 1);
  sceneEarth.add(objs.satBeacon);

  const beamGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(0, 0, 1),
  ]);
  objs.nadirBeam = new THREE.Line(
    beamGeo,
    new THREE.LineBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.95,
      blending: THREE.AdditiveBlending,
    })
  );
  sceneEarth.add(objs.nadirBeam);

  const swathPts = [];
  for (let i = 0; i <= 48; i++) {
    const a = (i / 48) * Math.PI * 2;
    swathPts.push(new THREE.Vector3(Math.cos(a) * 0.34, Math.sin(a) * 0.34, 0));
  }
  objs.swathRing = new THREE.LineLoop(
    new THREE.BufferGeometry().setFromPoints(swathPts),
    new THREE.LineBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.90,
      blending: THREE.AdditiveBlending,
    })
  );
  sceneEarth.add(objs.swathRing);
}

// ============================================================================
// Build Data-Dependent 3D Elements (Earth, Dipole, Umbra, Orbit Ring)
// ============================================================================
function buildEarthAndOrbitAssets(data, dayTex, specTex) {
  const meta = data?.meta || {};
  const R_E = (meta.R_earth_km || ORBIT_CONSTANTS.R_E_KM || 6378.14) * KM_TO_SCENE;
  state.pre.R_E = R_E;

  const sEciArr = meta.sun_eci || ORBIT_CONSTANTS.SUN_ECI || [0.78, 0.35, 0.518];
  const sunEci = new THREE.Vector3(sEciArr[0], sEciArr[1], sEciArr[2]).normalize();
  state.pre.sunEci.copy(sunEci);

  objs.sunLightEarth.position.copy(sunEci).multiplyScalar(45);
  resetCameras(true);

  // 1) Rotating ECEF Group (Earth + Atmosphere + Co-Rotating 11.7° Dipole)
  objs.earthEcefGroup = new THREE.Group();
  sceneEarth.add(objs.earthEcefGroup);

  objs.earthSurfMat = createEarthSurfaceMaterial(dayTex, specTex, sunEci);
  const earthMesh = new THREE.Mesh(new THREE.SphereGeometry(R_E, 96, 64), objs.earthSurfMat);
  earthMesh.rotation.x = Math.PI / 2;
  objs.earthEcefGroup.add(earthMesh);

  objs.earthAtmoMat = createAtmosphereHaloMaterial(sunEci);
  const atmoMesh = new THREE.Mesh(new THREE.SphereGeometry(R_E * 1.068, 72, 48), objs.earthAtmoMat);
  objs.earthEcefGroup.add(atmoMesh);

  // 2) Curved Live Rotating Earth Horizon Backdrop in Scene 1
  objs.earthBackdropPivot = new THREE.Group();
  objs.earthBackdropPivot.position.set(0, 0, 42.0);
  sceneOrbit.add(objs.earthBackdropPivot);

  objs.earthBackdropSurfMat = createEarthSurfaceMaterial(dayTex, specTex, new THREE.Vector3(1, 0, 0));
  const bgEarth = new THREE.Mesh(new THREE.SphereGeometry(35.6, 80, 56), objs.earthBackdropSurfMat);
  bgEarth.rotation.x = Math.PI / 2;
  objs.earthBackdropPivot.add(bgEarth);

  objs.earthBackdropAtmoMat = createAtmosphereHaloMaterial(new THREE.Vector3(1, 0, 0));
  const bgAtmo = new THREE.Mesh(new THREE.SphereGeometry(35.6 * 1.045, 64, 48), objs.earthBackdropAtmoMat);
  objs.earthBackdropPivot.add(bgAtmo);

  // 3) 11.7° Tilted Co-Rotating 3D Geomagnetic Dipole Field Lines
  objs.dipoleGroup = new THREE.Group();
  const epsRad = THREE.MathUtils.degToRad(meta.dip_tilt_deg || 11.7);
  const L_shell = 1.85;
  const nShells = 10;
  const thMin = Math.asin(Math.sqrt(1.0 / L_shell));

  const dipTiltGrp = new THREE.Group();
  dipTiltGrp.rotation.y = epsRad;
  objs.dipTiltGrp = dipTiltGrp;

  const dipMat = new THREE.LineBasicMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.42,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
  });

  for (let si = 0; si < nShells; si++) {
    const az = (si / nShells) * Math.PI * 2;
    const pts = [];
    const nPts = 64;
    for (let pi = 0; pi <= nPts; pi++) {
      const th = thMin + (pi / nPts) * (Math.PI - 2 * thMin);
      const r = L_shell * R_E * Math.sin(th) * Math.sin(th);
      pts.push(
        new THREE.Vector3(
          r * Math.sin(th) * Math.cos(az),
          r * Math.sin(th) * Math.sin(az),
          r * Math.cos(th)
        )
      );
    }
    dipTiltGrp.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), dipMat));
  }

  const magAxisGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, -R_E * 1.38),
    new THREE.Vector3(0, 0, R_E * 1.38),
  ]);
  dipTiltGrp.add(
    new THREE.Line(
      magAxisGeo,
      new THREE.LineBasicMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.48 })
    )
  );
  const mNorth = createTextSprite(`B_N (${(meta.dip_tilt_deg || 11.7).toFixed(1)}°)`, '#7dd3fc', 0.58);
  mNorth.position.set(0, 0, R_E * 1.48);
  dipTiltGrp.add(mNorth);
  objs.dipLabelSprite = mNorth;

  objs.dipoleGroup.add(dipTiltGrp);
  objs.earthEcefGroup.add(objs.dipoleGroup);

  // 4) 3D Translucent Earth Umbra Shadow Cylinder along -sunEci
  objs.umbraGroup = new THREE.Group();
  const umbraLen = 2.15 * R_E;
  const umbraRad = 1.003 * R_E;
  const antiSun = sunEci.clone().negate();

  const cylGeo = new THREE.CylinderGeometry(umbraRad, umbraRad, umbraLen, 64, 1, true);
  cylGeo.translate(0, umbraLen / 2, 0);

  const umbraMat = new THREE.ShaderMaterial({
    uniforms: {
      uColor: { value: new THREE.Color(0x28459e) },
    },
    side: THREE.DoubleSide,
    transparent: true,
    depthWrite: false,
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      varying vec3 vNormalView;
      varying vec3 vViewDir;
      void main() {
        vUv = uv;
        vec4 mv = modelViewMatrix * vec4(position, 1.0);
        vViewDir = normalize(-mv.xyz);
        vNormalView = normalize(normalMatrix * normal);
        gl_Position = projectionMatrix * mv;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uColor;
      varying vec2 vUv;
      varying vec3 vNormalView;
      varying vec3 vViewDir;
      void main() {
        float endFade = smoothstep(1.0, 0.72, vUv.y) * smoothstep(0.0, 0.08, vUv.y);
        float rimBase = clamp(1.0 - abs(dot(normalize(vNormalView), normalize(vViewDir))), 0.0001, 1.0);
        float rim = 0.38 + 0.62 * pow(rimBase, 1.5);
        float alpha = 0.24 * endFade * rim;
        gl_FragColor = vec4(uColor, alpha);
      }
    `,
  });

  const umbraCyl = new THREE.Mesh(cylGeo, umbraMat);
  const umbraAlign = new THREE.Group();
  umbraAlign.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), antiSun);
  umbraAlign.add(umbraCyl);
  objs.umbraAlign = umbraAlign;

  const capPts = [];
  for (let i = 0; i <= 64; i++) {
    const a = (i / 64) * Math.PI * 2;
    capPts.push(new THREE.Vector3(Math.cos(a) * umbraRad, umbraLen, Math.sin(a) * umbraRad));
  }
  umbraAlign.add(
    new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(capPts),
      new THREE.LineBasicMaterial({ color: 0x4f6ce8, transparent: true, opacity: 0.34 })
    )
  );
  for (let ri = 0; ri < 6; ri++) {
    const a = (ri / 6) * Math.PI * 2;
    const x = Math.cos(a) * umbraRad;
    const z = Math.sin(a) * umbraRad;
    umbraAlign.add(
      new THREE.Line(
        new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(x, 0, z),
          new THREE.Vector3(x, umbraLen, z),
        ]),
        new THREE.LineBasicMaterial({ color: 0x637ff2, transparent: true, opacity: 0.22 })
      )
    );
  }
  const umbLbl = createTextSprite('UMBRA', '#93a8f8', 0.65);
  umbLbl.position.set(0, umbraLen * 0.85, umbraRad + 0.75);
  umbraAlign.add(umbLbl);

  objs.umbraGroup.add(umbraAlign);
  sceneEarth.add(objs.umbraGroup);

  // 5) Sunlit (Gold) / Eclipse (Cobalt Blue) LEO Orbit Trajectory Ring
  objs.orbitRingGroup = new THREE.Group();
  const cSun = new THREE.Color(0xfbbf24);
  const cEcl = new THREE.Color(0x3b82f6);
  if (data && data.t && state.pre.rEciScene.length > 0) {
    const n = data.t.length;
    const ringPos = new Float32Array(n * 3);
    const ringCol = new Float32Array(n * 3);
    for (let i = 0; i < n; i++) {
      const p = state.pre.rEciScene[i];
      ringPos[i * 3] = p.x;
      ringPos[i * 3 + 1] = p.y;
      ringPos[i * 3 + 2] = p.z;
      const col = data.in_eclipse[i] ? cEcl : cSun;
      ringCol[i * 3] = col.r;
      ringCol[i * 3 + 1] = col.g;
      ringCol[i * 3 + 2] = col.b;
    }
    const orbGeo = new THREE.BufferGeometry();
    orbGeo.setAttribute('position', new THREE.BufferAttribute(ringPos, 3));
    orbGeo.setAttribute('color', new THREE.BufferAttribute(ringCol, 3));
    objs.orbitRingGroup.add(
      new THREE.Line(
        orbGeo,
        new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.92 })
      )
    );
  }
  sceneEarth.add(objs.orbitRingGroup);

  // 6) Distant Sun Direction Indicator Flare in ECI Scene
  objs.sunFlareGroup = new THREE.Group();
  sceneEarth.add(objs.sunFlareGroup);
  rebuildSunFlareVisual(sunEci, R_E);

  // 7) Phase 7: Live Osculating Orbit, Ap/Pe Markers, Dashed Target Circle & Flown Trail
  initLiveOrbitalVisuals();

  state.replayEnv = {
    sunEci: [sunEci.x, sunEci.y, sunEci.z],
    epsDeg: meta.dip_tilt_deg || 11.7,
    altKm: meta.alt_km ?? 512.0,
    incDeg: meta.inc_deg ?? 83.0,
  };

  applyLayerVisibility();
}

const OSC_MAX_PTS = 200;
const TARGET_ORB_PTS = 180;
const FLOWN_TRAIL_MAX = 420;
const _cOrbSun = new THREE.Color(0xfbbf24);
const _cOrbEcl = new THREE.Color(0x3b82f6);
const _cOrbReentry = new THREE.Color(0xf97316);
const _vApPeDir = new THREE.Vector3();
const _vOrbBasisA = new THREE.Vector3();
const _vOrbBasisB = new THREE.Vector3();

function initLiveOrbitalVisuals() {
  if (objs.liveOrbitalGroup) return;

  const grp = new THREE.Group();
  objs.liveOrbitalGroup = grp;

  // 1) Dynamic Osculating Orbit Line (pre-allocated for zero GC allocations at 60 FPS)
  objs.oscOrbitPos = new Float32Array(OSC_MAX_PTS * 3);
  objs.oscOrbitCol = new Float32Array(OSC_MAX_PTS * 3);
  const oscGeo = new THREE.BufferGeometry();
  oscGeo.setAttribute('position', new THREE.BufferAttribute(objs.oscOrbitPos, 3));
  oscGeo.setAttribute('color', new THREE.BufferAttribute(objs.oscOrbitCol, 3));
  oscGeo.setDrawRange(0, 0);
  objs.oscOrbitLine = new THREE.Line(
    oscGeo,
    new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.94 })
  );
  objs.oscOrbitLine.frustumCulled = false;
  grp.add(objs.oscOrbitLine);

  // 2) Glowing Apogee (Ap) Marker (Gold Diamond + Halo + Sprite Label)
  const apGrp = new THREE.Group();
  const apMesh = new THREE.Mesh(
    new THREE.OctahedronGeometry(0.175, 0),
    new THREE.MeshStandardMaterial({
      color: 0xfbbf24,
      emissive: 0xf59e0b,
      emissiveIntensity: 1.15,
      metalness: 0.25,
      roughness: 0.25,
    })
  );
  apGrp.add(apMesh);
  const apGlow = new THREE.Sprite(
    new THREE.SpriteMaterial({
      map: createGlowTexture('rgba(254, 243, 199, 0.95)', 'rgba(251, 191, 36, 0.42)'),
      blending: THREE.AdditiveBlending,
      transparent: true,
      depthWrite: false,
    })
  );
  apGlow.scale.set(0.88, 0.88, 1);
  apGrp.add(apGlow);
  objs.apLabelSprite = createTextSprite('Ap', '#fde68a', 0.42);
  apGrp.add(objs.apLabelSprite);
  apGrp.visible = false;
  objs.apMarkerGroup = apGrp;
  grp.add(apGrp);

  // 3) Glowing Perigee (Pe) Marker (Cyan Diamond + Halo + Sprite Label)
  const peGrp = new THREE.Group();
  const peMesh = new THREE.Mesh(
    new THREE.OctahedronGeometry(0.175, 0),
    new THREE.MeshStandardMaterial({
      color: 0x22d3ee,
      emissive: 0x06b6d4,
      emissiveIntensity: 1.15,
      metalness: 0.25,
      roughness: 0.25,
    })
  );
  peGrp.add(peMesh);
  const peGlow = new THREE.Sprite(
    new THREE.SpriteMaterial({
      map: createGlowTexture('rgba(207, 250, 254, 0.95)', 'rgba(34, 211, 238, 0.42)'),
      blending: THREE.AdditiveBlending,
      transparent: true,
      depthWrite: false,
    })
  );
  peGlow.scale.set(0.88, 0.88, 1);
  peGrp.add(peGlow);
  objs.peLabelSprite = createTextSprite('Pe', '#67e8f9', 0.42);
  peGrp.add(objs.peLabelSprite);
  peGrp.visible = false;
  objs.peMarkerGroup = peGrp;
  grp.add(peGrp);

  // 4) Subtle Dashed Emerald Target Orbit Circle (shown during Hohmann Raising)
  objs.targetOrbitPos = new Float32Array((TARGET_ORB_PTS + 1) * 3);
  const tgtGeo = new THREE.BufferGeometry();
  tgtGeo.setAttribute('position', new THREE.BufferAttribute(objs.targetOrbitPos, 3));
  tgtGeo.setDrawRange(0, 0);
  objs.targetOrbitLine = new THREE.Line(
    tgtGeo,
    new THREE.LineDashedMaterial({
      color: 0x34d399,
      dashSize: 0.36,
      gapSize: 0.22,
      transparent: true,
      opacity: 0.80,
    })
  );
  objs.targetOrbitLine.frustumCulled = false;
  objs.targetOrbitLine.visible = false;
  grp.add(objs.targetOrbitLine);

  // 5) Subtle Glowing Flown Orbit Trail
  objs.flownTrailPos = new Float32Array(FLOWN_TRAIL_MAX * 3);
  objs.flownTrailCol = new Float32Array(FLOWN_TRAIL_MAX * 3);
  const flownGeo = new THREE.BufferGeometry();
  flownGeo.setAttribute('position', new THREE.BufferAttribute(objs.flownTrailPos, 3));
  flownGeo.setAttribute('color', new THREE.BufferAttribute(objs.flownTrailCol, 3));
  flownGeo.setDrawRange(0, 0);
  objs.flownTrailLine = new THREE.Line(
    flownGeo,
    new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.88,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    })
  );
  objs.flownTrailLine.frustumCulled = false;
  grp.add(objs.flownTrailLine);

  sceneEarth.add(grp);
}

function updateFlownOrbitTrailVisual(snap) {
  if (!objs.flownTrailLine || !state.liveEngine || typeof state.liveEngine.getFlownTrail !== 'function') {
    if (objs.flownTrailLine) objs.flownTrailLine.visible = false;
    return;
  }
  const trail = state.liveEngine.getFlownTrail();
  if (!Array.isArray(trail) || trail.length < 2) {
    objs.flownTrailLine.visible = false;
    return;
  }

  const maxPts = Math.min(FLOWN_TRAIL_MAX, trail.length);
  const stride = trail.length > FLOWN_TRAIL_MAX ? trail.length / FLOWN_TRAIL_MAX : 1;
  const pos = objs.flownTrailPos;
  const col = objs.flownTrailCol;
  const isBurning = snap && snap.throttle > 0.01;
  const isIon = snap && snap.propulsion_type === 'electric';
  const headR = isBurning ? (isIon ? 0.22 : 1.0) : 0.35;
  const headG = isBurning ? (isIon ? 0.92 : 0.56) : 0.86;
  const headB = isBurning ? (isIon ? 1.0 : 0.20) : 1.0;

  for (let i = 0; i < maxPts; i++) {
    const srcIdx = i === maxPts - 1 ? trail.length - 1 : Math.floor(i * stride);
    const pt = trail[srcIdx];
    const x = Array.isArray(pt) ? pt[0] : pt.x;
    const y = Array.isArray(pt) ? pt[1] : pt.y;
    const z = Array.isArray(pt) ? pt[2] : pt.z;
    pos[i * 3] = x;
    pos[i * 3 + 1] = y;
    pos[i * 3 + 2] = z;

    const frac = i / Math.max(1, maxPts - 1);
    const fade = 0.08 + 0.86 * Math.pow(frac, 1.8);
    col[i * 3] = (0.20 + 0.80 * headR) * fade;
    col[i * 3 + 1] = (0.30 + 0.70 * headG) * fade;
    col[i * 3 + 2] = (0.65 + 0.35 * headB) * fade;
  }

  objs.flownTrailLine.geometry.setDrawRange(0, maxPts);
  objs.flownTrailLine.geometry.attributes.position.needsUpdate = true;
  objs.flownTrailLine.geometry.attributes.color.needsUpdate = true;
  objs.flownTrailLine.visible = true;
}

function updateLiveOsculatingOrbitVisual(snap, force = false) {
  if (!objs.liveOrbitalGroup || state.engine !== 'live' || !state.liveEngine) return;
  if (typeof state.liveEngine.getLiveOsculatingOrbit !== 'function') {
    objs.liveOrbitalGroup.visible = false;
    if (objs.orbitRingGroup) objs.orbitRingGroup.visible = true;
    return;
  }

  const nowMs = performance.now();
  const apKm = Number.isFinite(snap?.apogee_km) ? snap.apogee_km : 512.0;
  const peKm = Number.isFinite(snap?.perigee_km) ? snap.perigee_km : 512.0;
  const maneuver = snap?.maneuver_mode || 'none';
  const burning = (snap?.throttle || 0) > 0.01;
  const deltaAlt = Math.abs(apKm - state.liveLastApKm) + Math.abs(peKm - state.liveLastPeKm);
  const elapsed = nowMs - state.liveLastOscUpdateMs;

  const shouldUpdate =
    force ||
    maneuver !== state.liveLastOscManeuver ||
    (burning && elapsed >= 160) ||
    deltaAlt >= 0.4 ||
    elapsed >= 550;

  if (!shouldUpdate) return;

  state.liveLastOscUpdateMs = nowMs;
  state.liveLastOscManeuver = maneuver;
  state.liveLastApKm = apKm;
  state.liveLastPeKm = peKm;

  const osc = state.liveEngine.getLiveOsculatingOrbit(160);
  if (!osc || !Array.isArray(osc.r_eci_units) || osc.r_eci_units.length < 2) {
    return;
  }

  const R_E = osc.R_E_units || state.pre.R_E || 6.37814;
  const reentryRad = R_E + 120.0 * KM_TO_SCENE;
  const pts = osc.r_eci_units;
  const ecl = osc.in_eclipse || [];
  const n = Math.min(OSC_MAX_PTS - 1, pts.length);
  const closed =
    Math.hypot(
      pts[0][0] - pts[n - 1][0],
      pts[0][1] - pts[n - 1][1],
      pts[0][2] - pts[n - 1][2]
    ) < 1e-3;
  const count = closed ? n : n + 1;

  const pos = objs.oscOrbitPos;
  const col = objs.oscOrbitCol;
  for (let i = 0; i < count; i++) {
    const idx = i < n ? i : 0;
    const p = pts[idx];
    pos[i * 3] = p[0];
    pos[i * 3 + 1] = p[1];
    pos[i * 3 + 2] = p[2];
    const rLen = Math.hypot(p[0], p[1], p[2]);
    const c = rLen < reentryRad ? _cOrbReentry : ecl[idx] ? _cOrbEcl : _cOrbSun;
    col[i * 3] = c.r;
    col[i * 3 + 1] = c.g;
    col[i * 3 + 2] = c.b;
  }

  objs.oscOrbitLine.geometry.setDrawRange(0, count);
  objs.oscOrbitLine.geometry.attributes.position.needsUpdate = true;
  objs.oscOrbitLine.geometry.attributes.color.needsUpdate = true;

  // Apogee & Perigee Glowing Markers when eccentricity e > 0.002
  const ecc = Number.isFinite(osc.ecc) ? osc.ecc : snap?.ecc || 0;
  const showApPe = ecc > 0.002 && Array.isArray(osc.apogee_eci_units) && Array.isArray(osc.perigee_eci_units);
  if (showApPe) {
    const ap = osc.apogee_eci_units;
    const pe = osc.perigee_eci_units;
    if (Number.isFinite(ap[0]) && Number.isFinite(pe[0])) {
      objs.apMarkerGroup.position.set(ap[0], ap[1], ap[2]);
      _vApPeDir.set(ap[0], ap[1], ap[2]).normalize().multiplyScalar(0.58);
      objs.apLabelSprite.position.copy(_vApPeDir);
      const dispAp = Number.isFinite(osc.apogee_km) ? osc.apogee_km : apKm;
      updateTextSprite(objs.apLabelSprite, `Ap ${Math.round(dispAp)}km`, '#fde68a');
      objs.apMarkerGroup.visible = true;

      objs.peMarkerGroup.position.set(pe[0], pe[1], pe[2]);
      _vApPeDir.set(pe[0], pe[1], pe[2]).normalize().multiplyScalar(0.58);
      objs.peLabelSprite.position.copy(_vApPeDir);
      const dispPe = Number.isFinite(osc.perigee_km) ? osc.perigee_km : peKm;
      const peCol = dispPe < 120 ? '#fb923c' : '#67e8f9';
      updateTextSprite(objs.peLabelSprite, `Pe ${Math.round(dispPe)}km`, peCol);
      objs.peMarkerGroup.visible = true;
    } else {
      objs.apMarkerGroup.visible = false;
      objs.peMarkerGroup.visible = false;
    }
  } else {
    objs.apMarkerGroup.visible = false;
    objs.peMarkerGroup.visible = false;
  }

  // Subtle Dashed Emerald Target Orbit Circle during Hohmann Raising
  const tgtArr = Array.isArray(osc.target_orbit_units) && osc.target_orbit_units.length >= 2
    ? osc.target_orbit_units
    : Array.isArray(osc.target_r_units) && osc.target_r_units.length >= 2
    ? osc.target_r_units
    : null;
  const tgtScalar = typeof osc.target_r_units === 'number' && Number.isFinite(osc.target_r_units) && osc.target_r_units > R_E
    ? osc.target_r_units
    : null;
  const showTarget = maneuver === 'hohmann' || Boolean(tgtArr) || Boolean(tgtScalar);

  if (showTarget) {
    const tPos = objs.targetOrbitPos;
    let tCount = 0;
    if (tgtArr) {
      const m = Math.min(TARGET_ORB_PTS - 1, tgtArr.length);
      const isClosed =
        Math.hypot(
          tgtArr[0][0] - tgtArr[m - 1][0],
          tgtArr[0][1] - tgtArr[m - 1][1],
          tgtArr[0][2] - tgtArr[m - 1][2]
        ) < 1e-3;
      tCount = isClosed ? m : m + 1;
      for (let i = 0; i < tCount; i++) {
        const idx = i < m ? i : 0;
        tPos[i * 3] = tgtArr[idx][0];
        tPos[i * 3 + 1] = tgtArr[idx][1];
        tPos[i * 3 + 2] = tgtArr[idx][2];
      }
    } else {
      const rTgt = tgtScalar ?? R_E + ((snap?.target_alt_km ?? 650.0) * KM_TO_SCENE);
      // Build circle in current instantaneous orbital plane using o_x and -o_z basis
      _vOrbBasisA.set(snap.o_x[0], snap.o_x[1], snap.o_x[2]).normalize();
      _vOrbBasisB.set(-snap.o_z[0], -snap.o_z[1], -snap.o_z[2]).normalize();
      const segs = 160;
      for (let i = 0; i <= segs; i++) {
        const ang = (i / segs) * Math.PI * 2;
        const ca = Math.cos(ang) * rTgt;
        const sa = Math.sin(ang) * rTgt;
        tPos[i * 3] = _vOrbBasisA.x * ca + _vOrbBasisB.x * sa;
        tPos[i * 3 + 1] = _vOrbBasisA.y * ca + _vOrbBasisB.y * sa;
        tPos[i * 3 + 2] = _vOrbBasisA.z * ca + _vOrbBasisB.z * sa;
      }
      tCount = segs + 1;
    }
    objs.targetOrbitLine.geometry.setDrawRange(0, tCount);
    objs.targetOrbitLine.geometry.attributes.position.needsUpdate = true;
    objs.targetOrbitLine.computeLineDistances();
    objs.targetOrbitLine.visible = true;
  } else {
    objs.targetOrbitLine.visible = false;
  }

  // Update Flown Orbit Trail
  updateFlownOrbitTrailVisual(snap);

  // Sync ECI Legend Pills & Orbit Ring Layer Visibility
  if (dom.legApPe) dom.legApPe.classList.toggle('hidden', !(state.layers.osculating && showApPe));
  if (dom.legTargetOrb) dom.legTargetOrb.classList.toggle('hidden', !(state.layers.osculating && showTarget));

  if (objs.orbitRingGroup) objs.orbitRingGroup.visible = false;
  objs.liveOrbitalGroup.visible = state.layers.osculating;
}

function rebuildSunFlareVisual(sunEci, R_E) {
  if (!objs.sunFlareGroup) return;
  while (objs.sunFlareGroup.children.length > 0) {
    const ch = objs.sunFlareGroup.children[0];
    objs.sunFlareGroup.remove(ch);
    disposeGroupResources(ch);
  }
  const sunPosFar = sunEci.clone().multiplyScalar(R_E * 2.55);
  const flare = new THREE.Sprite(
    new THREE.SpriteMaterial({
      map: createGlowTexture('rgba(255, 252, 224, 1.0)', 'rgba(251, 191, 36, 0.42)'),
      blending: THREE.AdditiveBlending,
      transparent: true,
      depthWrite: false,
    })
  );
  flare.position.copy(sunPosFar);
  flare.scale.set(2.8, 2.8, 1);
  objs.sunFlareGroup.add(flare);

  const sunRayGeo = new THREE.BufferGeometry().setFromPoints([
    sunEci.clone().multiplyScalar(R_E * 1.45),
    sunPosFar,
  ]);
  objs.sunFlareGroup.add(
    new THREE.Line(
      sunRayGeo,
      new THREE.LineBasicMaterial({ color: 0xfbbf24, transparent: true, opacity: 0.35 })
    )
  );
  const sunLbl = createTextSprite('☀ SUN', '#fde68a', 0.72);
  sunLbl.position.copy(sunPosFar).add(new THREE.Vector3(0, 0, 1.1));
  objs.sunFlareGroup.add(sunLbl);
}

function rebuildOrbitAndEnv(geom) {
  if (!geom || !objs.orbitRingGroup) return;

  const R_E = geom.R_E_units || state.pre.R_E || 6.37814;
  state.pre.R_E = R_E;

  // 1) Rebuild ECI Sunlit (Gold) / Eclipse (Cobalt Blue) Orbit Ring
  while (objs.orbitRingGroup.children.length > 0) {
    const ch = objs.orbitRingGroup.children[0];
    objs.orbitRingGroup.remove(ch);
    disposeGroupResources(ch);
  }

  const pts = geom.r_eci_units || [];
  const ecl = geom.in_eclipse || [];
  if (pts.length >= 2) {
    const cSun = new THREE.Color(0xfbbf24);
    const cEcl = new THREE.Color(0x3b82f6);
    const n = pts.length;
    const closed =
      Math.hypot(
        pts[0][0] - pts[n - 1][0],
        pts[0][1] - pts[n - 1][1],
        pts[0][2] - pts[n - 1][2]
      ) < 1e-4;
    const count = closed ? n : n + 1;
    const ringPos = new Float32Array(count * 3);
    const ringCol = new Float32Array(count * 3);

    for (let i = 0; i < count; i++) {
      const idx = i < n ? i : 0;
      const p = pts[idx];
      ringPos[i * 3] = p[0];
      ringPos[i * 3 + 1] = p[1];
      ringPos[i * 3 + 2] = p[2];
      const col = ecl[idx] ? cEcl : cSun;
      ringCol[i * 3] = col.r;
      ringCol[i * 3 + 1] = col.g;
      ringCol[i * 3 + 2] = col.b;
    }

    const orbGeo = new THREE.BufferGeometry();
    orbGeo.setAttribute('position', new THREE.BufferAttribute(ringPos, 3));
    orbGeo.setAttribute('color', new THREE.BufferAttribute(ringCol, 3));
    objs.orbitRingGroup.add(
      new THREE.Line(
        orbGeo,
        new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.92 })
      )
    );
  }

  // 2) Update Sun Direction, Earth Day/Night Shader, Directional Light, Umbra & Sun Flare
  const sArr = geom.sun_eci || [0.780303, 0.350136, 0.518201];
  const sunEci = new THREE.Vector3(sArr[0], sArr[1], sArr[2]);
  if (sunEci.lengthSq() < 1e-8) sunEci.set(0.780303, 0.350136, 0.518201);
  sunEci.normalize();
  state.pre.sunEci.copy(sunEci);

  if (objs.sunLightEarth) {
    objs.sunLightEarth.position.copy(sunEci).multiplyScalar(45);
  }
  if (objs.earthSurfMat) {
    objs.earthSurfMat.uniforms.uSunDir.value.copy(sunEci);
  }
  if (objs.earthAtmoMat) {
    objs.earthAtmoMat.uniforms.uSunDir.value.copy(sunEci);
  }
  if (objs.umbraAlign) {
    const antiSun = sunEci.clone().negate();
    objs.umbraAlign.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), antiSun);
  }
  rebuildSunFlareVisual(sunEci, R_E);

  // 3) Update Geomagnetic Dipole Tilt & Legend Label
  const epsRad = Number.isFinite(geom.eps_rad)
    ? geom.eps_rad
    : THREE.MathUtils.degToRad(geom.eps_deg ?? 11.7);
  const epsDeg = epsRad * RAD2DEG;
  if (objs.dipTiltGrp) {
    objs.dipTiltGrp.rotation.y = epsRad;
    if (objs.dipLabelSprite) {
      objs.dipTiltGrp.remove(objs.dipLabelSprite);
      disposeGroupResources(objs.dipLabelSprite);
      const newLbl = createTextSprite(`B_N (${epsDeg.toFixed(1)}°)`, '#7dd3fc', 0.58);
      newLbl.position.set(0, 0, R_E * 1.48);
      objs.dipTiltGrp.add(newLbl);
      objs.dipLabelSprite = newLbl;
    }
  }
  if (dom.legDipoleText) {
    dom.legDipoleText.textContent = `${epsDeg.toFixed(1)}° Dipole`;
  }

  // 4) Update Right-Panel ECI HUD Title & Top-Left Brand Subtitle
  const altKm = Number.isFinite(geom.alt_km) ? geom.alt_km : 512.0;
  const incDeg = Number.isFinite(geom.inc_deg) ? geom.inc_deg : 83.0;
  if (dom.earthPaneTitle) {
    dom.earthPaneTitle.textContent = `ECI FRAME · LEO h = ${Math.round(altKm)} km, i = ${incDeg.toFixed(1)}°`;
  }
  if (dom.brandSub) {
    dom.brandSub.textContent = `LEO ${Math.round(altKm)} KM · ${incDeg.toFixed(1)}° INC`;
  }
}

function applyReplayOrbitAndEnv() {
  if (!state.data || !state.pre.rEciScene.length) return;
  const rUnits = state.pre.rEciScene.map((v) => [v.x, v.y, v.z]);
  rebuildOrbitAndEnv({
    r_eci_units: rUnits,
    in_eclipse: state.data.in_eclipse,
    sun_eci: state.replayEnv.sunEci,
    R_E_units: state.pre.R_E,
    eps_rad: THREE.MathUtils.degToRad(state.replayEnv.epsDeg),
    alt_km: state.replayEnv.altKm,
    inc_deg: state.replayEnv.incDeg,
  });
}

function resetCameras(immediate = false) {
  cameraOrbit.position.set(4.35, -5.05, -2.75);
  controlsOrbit.target.set(0, 0, 0.25);

  const s = state.pre.sunEci;
  const sunAz = Math.atan2(s.y, s.x);
  const camAz = sunAz - 0.92;
  const camEl = 0.38;
  const dist = 20.8;
  cameraEarth.position.set(
    dist * Math.cos(camEl) * Math.cos(camAz),
    dist * Math.cos(camEl) * Math.sin(camAz),
    dist * Math.sin(camEl)
  );
  controlsEarth.target.set(0, 0, 0);

  if (immediate) {
    controlsOrbit.update();
    controlsEarth.update();
  }
}

// ============================================================================
// Telemetry Precomputation & Smooth 60 FPS Interpolation (MATLAB Replay)
// ============================================================================
function normalizeQuatFromScalarFirst(arr, out = null) {
  const q = out || new THREE.Quaternion();
  return q.set(arr[1], arr[2], arr[3], arr[0]).normalize();
}

function precomputeTelemetry(data) {
  const n = data.t.length;
  state.duration = data.meta?.duration_s || data.t[n - 1] || 5400;
  dom.scrubber.max = String(state.duration);

  const pre = state.pre;
  pre.qM1True = new Array(n);
  pre.qM1Mekf = new Array(n);
  pre.qM2Ctrl = new Array(n);
  pre.qOrb2Eci = new Array(n);
  pre.rEciScene = new Array(n);
  pre.bOrb = new Array(n);
  pre.sunOrb = new Array(n);
  pre.wBi = new Array(n);
  pre.mMtq = new Array(n);
  pre.zTipM1 = new Array(n);
  pre.zTipM2 = new Array(n);

  const vx = new THREE.Vector3();
  const vy = new THREE.Vector3();
  const vz = new THREE.Vector3();
  const zUnit = new THREE.Vector3(0, 0, 1);

  let rwMax = 0.02;
  for (let i = 0; i < n; i++) {
    const q1 = normalizeQuatFromScalarFirst(data.mode1_mekf.q_true[i]);
    const q1Hat = normalizeQuatFromScalarFirst(data.mode1_mekf.q_mekf[i]);
    const q2 = normalizeQuatFromScalarFirst(data.mode2_ctrl.q_ctrl[i]);
    pre.qM1True[i] = q1;
    pre.qM1Mekf[i] = q1Hat;
    pre.qM2Ctrl[i] = q2;

    vx.set(data.o_x[i][0], data.o_x[i][1], data.o_x[i][2]).normalize();
    vy.set(data.o_y[i][0], data.o_y[i][1], data.o_y[i][2]).normalize();
    vz.set(data.o_z[i][0], data.o_z[i][1], data.o_z[i][2]).normalize();
    _m4.makeBasis(vx, vy, vz);
    pre.qOrb2Eci[i] = new THREE.Quaternion().setFromRotationMatrix(_m4).normalize();

    pre.rEciScene[i] = new THREE.Vector3(
      data.r_eci_km[i][0] * KM_TO_SCENE,
      data.r_eci_km[i][1] * KM_TO_SCENE,
      data.r_eci_km[i][2] * KM_TO_SCENE
    );
    pre.bOrb[i] = new THREE.Vector3(data.B_orb_unit[i][0], data.B_orb_unit[i][1], data.B_orb_unit[i][2]);
    pre.sunOrb[i] = new THREE.Vector3(data.sun_orb[i][0], data.sun_orb[i][1], data.sun_orb[i][2]);
    pre.wBi[i] = new THREE.Vector3(
      data.mode2_ctrl.w_bi_rad_s[i][0],
      data.mode2_ctrl.w_bi_rad_s[i][1],
      data.mode2_ctrl.w_bi_rad_s[i][2]
    );
    pre.mMtq[i] = new THREE.Vector3(
      data.mode2_ctrl.m_mtq_Am2[i][0],
      data.mode2_ctrl.m_mtq_Am2[i][1],
      data.mode2_ctrl.m_mtq_Am2[i][2]
    );

    pre.zTipM1[i] = zUnit.clone().applyQuaternion(q1).multiplyScalar(1.48);
    pre.zTipM2[i] = zUnit.clone().applyQuaternion(q2).multiplyScalar(1.48);

    const h = data.mode2_ctrl.h_rw_mNms[i];
    rwMax = Math.max(rwMax, Math.abs(h[0]), Math.abs(h[1]), Math.abs(h[2]));
  }
  pre.rwMax = Math.max(0.02, rwMax * 1.15);

  const ecl = [];
  let inE = false;
  let startT = 0;
  for (let i = 0; i < n; i++) {
    if (data.in_eclipse[i] && !inE) {
      inE = true;
      startT = data.t[i];
    } else if (!data.in_eclipse[i] && inE) {
      inE = false;
      ecl.push([startT, data.t[i]]);
    }
  }
  if (inE) ecl.push([startT, data.t[n - 1]]);
  pre.eclipseIntervals = ecl;

  const meta = data.meta || {};
  const fw = meta.fault_windows || [];
  state.bookmarks.start = 0;
  state.bookmarks.switch = meta.t_switch_s ?? 2200;

  if (fw.length >= 1) {
    state.bookmarks.f1 = Math.min(state.duration, fw[0].t_start + (fw[0].t_end - fw[0].t_start) * 0.45);
  }
  if (fw.length >= 2) {
    state.bookmarks.eclipse = Math.min(state.duration, fw[1].t_start + (fw[1].t_end - fw[1].t_start) * 0.55);
  } else if (ecl.length > 0) {
    state.bookmarks.eclipse = 0.5 * (ecl[0][0] + ecl[0][1]);
  }
  if (fw.length >= 3) {
    state.bookmarks.f3 = Math.min(state.duration, fw[2].t_start + (fw[2].t_end - fw[2].t_start) * 0.45);
  }

  if (dom.brandSub && meta.alt_km != null && meta.inc_deg != null) {
    dom.brandSub.textContent = `LEO ${Number(meta.alt_km).toFixed(0)} KM · ${Number(meta.inc_deg).toFixed(1)}° INC`;
  }
  if (meta.true_bm_uT) {
    const b = meta.true_bm_uT;
    dom.valM1TrueBias.textContent = `[${b[0].toFixed(2)}, ${b[1].toFixed(2)}, ${b[2].toFixed(2)}]`;
  }
}

function lerpNum(a, b, alpha) {
  return a + (b - a) * alpha;
}

function lerpLonDeg(a, b, alpha) {
  let d = b - a;
  if (d > 180) d -= 360;
  if (d < -180) d += 360;
  let out = a + d * alpha;
  if (out > 180) out -= 360;
  if (out < -180) out += 360;
  return out;
}

function getSampleFrame(simTime) {
  const data = state.data;
  const n = data.t.length;
  const dt = data.meta?.dt_s || 10.0;
  const clamped = Math.max(0, Math.min(state.duration, simTime));
  const fIdx = clamped / dt;
  const i0 = Math.min(n - 2, Math.max(0, Math.floor(fIdx)));
  const i1 = i0 + 1;
  const alpha = Math.max(0, Math.min(1, fIdx - i0));
  const iNear = alpha < 0.5 ? i0 : i1;
  return { i0, i1, iNear, alpha, t: clamped };
}

function formatMET(seconds) {
  const s = Math.max(0, Math.floor(seconds));
  const hh = String(Math.floor(s / 3600)).padStart(2, '0');
  const mm = String(Math.floor((s % 3600) / 60)).padStart(2, '0');
  const ss = String(s % 60).padStart(2, '0');
  return `T+ ${hh}:${mm}:${ss}`;
}

function formatErrCompact(deg) {
  if (!Number.isFinite(deg)) return '--';
  if (deg < 0.05) return `${(deg * 3600).toFixed(0)}"`;
  if (deg < 1.0) return `${deg.toFixed(3)}°`;
  if (deg < 10.0) return `${deg.toFixed(2)}°`;
  return `${deg.toFixed(1)}°`;
}

function updateRwMiniBars(bars, vals, hArr, maxScale) {
  for (let ax = 0; ax < 3; ax++) {
    const hv = hArr[ax];
    const pct = Math.min(50, (Math.abs(hv) / maxScale) * 50);
    const bar = bars[ax];
    bar.style.width = `${pct.toFixed(1)}%`;
    bar.style.left = hv >= 0 ? '50%' : `${(50 - pct).toFixed(1)}%`;
    bar.style.background = hv >= 0 ? '#38bdf8' : '#a78bfa';
    vals[ax].textContent = `${hv >= 0 ? '+' : ''}${hv.toFixed(2)}`;
  }
}

// ============================================================================
// LIVE SANDBOX: 3D Scene, HUD Badges, Cockpit Metrics & Live Charts
// ============================================================================
function updateLiveScene(snap) {
  if (!snap || !state.loaded) return;

  // 1) Shared Orbit & Attitude Quaternions
  normalizeQuatFromScalarFirst(snap.q_true, _qA);
  normalizeQuatFromScalarFirst(snap.q_hat, _qRef);
  normalizeQuatFromScalarFirst(snap.q_target, _qTarget);

  _vX.set(snap.o_x[0], snap.o_x[1], snap.o_x[2]).normalize();
  _vY.set(snap.o_y[0], snap.o_y[1], snap.o_y[2]).normalize();
  _vZ.set(snap.o_z[0], snap.o_z[1], snap.o_z[2]).normalize();
  _m4.makeBasis(_vX, _vY, _vZ);
  _qOrb2Eci.setFromRotationMatrix(_m4).normalize();

  _vPos.set(
    snap.r_eci_km[0] * KM_TO_SCENE,
    snap.r_eci_km[1] * KM_TO_SCENE,
    snap.r_eci_km[2] * KM_TO_SCENE
  );
  _vBOrb.set(snap.B_orb_unit[0], snap.B_orb_unit[1], snap.B_orb_unit[2]).normalize();
  _vSunOrb.set(snap.sun_orb[0], snap.sun_orb[1], snap.sun_orb[2]).normalize();
  const inEclipse = Boolean(snap.in_eclipse);

  // 2) Apply CubeSat, Emerald MEKF Cage, and Cyan Target Reference Cage
  objs.cubeSatOrbit.root.quaternion.copy(_qA);
  objs.refCage.group.quaternion.copy(_qRef);
  objs.refCage.group.visible = state.layers.wireframe;
  objs.refCage.material.color.setHex(0x34d399);

  const gncState = snap.gnc_state || 'IDLE';
  const maneuverMode = snap.maneuver_mode || 'none';
  const gncPointing = gncState === 'SLEW_TO_BURN' || gncState === 'BURN_ACTIVE';
  const hasTarget = snap.active_mode === 'nadir' || snap.active_mode === 'custom' || gncPointing;
  objs.targetCage.group.quaternion.copy(_qTarget);
  objs.targetCage.group.visible = state.layers.wireframe && hasTarget;
  objs.naiveCage.group.visible = false;

  // Phase 7: 3D Animated Rocket / Electric-Ion Exhaust Plumes on BOTH CubeSat views
  const throttle = Number.isFinite(snap.throttle) ? snap.throttle : 0;
  const propType = snap.propulsion_type || 'chemical';
  const plumeTimeSec = performance.now() * 0.001;
  updateCubeSatThruster(objs.cubeSatOrbit, throttle, propType, plumeTimeSec);
  updateCubeSatThruster(objs.cubeSatEci, throttle, propType, plumeTimeSec);

  // Update Star Tracker (-Z_B) Boresight Frustum color (emerald lock vs dim red blind)
  if (objs.cubeSatOrbit.stCone) {
    objs.cubeSatOrbit.stCone.visible = state.layers.fov;
    if (snap.st_valid) {
      objs.cubeSatOrbit.stConeMat.uniforms.uColor.value.setHex(0x34d399);
      objs.cubeSatOrbit.stConeMat.uniforms.uOpacity.value = 0.34;
      objs.cubeSatOrbit.stLensMat.color.setHex(0x34d399);
      objs.cubeSatOrbit.stLensMat.emissive.setHex(0x10b981);
    } else {
      objs.cubeSatOrbit.stConeMat.uniforms.uColor.value.setHex(0xef4444);
      objs.cubeSatOrbit.stConeMat.uniforms.uOpacity.value = 0.16;
      objs.cubeSatOrbit.stLensMat.color.setHex(0xf87171);
      objs.cubeSatOrbit.stLensMat.emissive.setHex(0x991b1b);
    }
  }

  // Spin Reaction Wheel Flywheels proportionally to live RW momentum (only while running)
  const hRw = snap.h_rw_mNms;
  if (state.playing) {
    objs.cubeSatOrbit.rwMeshes[0].rotation.y += hRw[2] * 0.45;
    objs.cubeSatOrbit.rwMeshes[1].rotation.y += hRw[0] * 0.45;
    objs.cubeSatOrbit.rwMeshes[2].rotation.y += hRw[1] * 0.45;
  }

  // Orbit-Frame Lighting & Curved Earth Horizon Backdrop
  objs.sunLightOrbit.position.copy(_vSunOrb).multiplyScalar(14);
  objs.sunLightOrbit.intensity = inEclipse ? 0.25 : 3.35;
  objs.earthshineLightOrbit.intensity = inEclipse ? 1.35 : 0.95;

  if (objs.earthBackdropPivot) {
    _qEci2Orb.copy(_qOrb2Eci).invert();
    _qGmst.setFromAxisAngle(_vZAxis, snap.gmst_rad);
    objs.earthBackdropPivot.quaternion.copy(_qEci2Orb).multiply(_qGmst);
    objs.earthBackdropSurfMat.uniforms.uSunDir.value.copy(_vSunOrb);
    objs.earthBackdropAtmoMat.uniforms.uSunDir.value.copy(_vSunOrb);
  }

  // Update Live Boresight (+Z_B) Fading Ribbon Trail
  _vB.set(0, 0, state.zTipDist || 1.48).applyQuaternion(_qA);
  if (
    state.liveTrail.length === 0 ||
    snap.t - state.liveLastTrailT >= 0.2 ||
    state.liveTrail[state.liveTrail.length - 1].distanceToSquared(_vB) > 0.0025
  ) {
    state.liveTrail.push(_vB.clone());
    if (state.liveTrail.length > TRAIL_SAMPLES) {
      state.liveTrail.shift();
    }
    state.liveLastTrailT = snap.t;
  }

  const trailPos = objs.trailPositions;
  const trailCol = objs.trailColors;
  const tLen = state.liveTrail.length;
  const headColor = hasTarget ? [0.22, 0.85, 0.98] : [0.98, 0.75, 0.16];
  for (let k = 0; k < TRAIL_SAMPLES; k++) {
    const frac = k / (TRAIL_SAMPLES - 1);
    const fade = Math.pow(frac, 2.2);
    let pt;
    if (k === TRAIL_SAMPLES - 1 || tLen === 0) {
      pt = _vB;
    } else {
      const idx = Math.min(tLen - 1, Math.floor(frac * tLen));
      pt = state.liveTrail[idx];
    }
    trailPos[k * 3] = pt.x;
    trailPos[k * 3 + 1] = pt.y;
    trailPos[k * 3 + 2] = pt.z;
    trailCol[k * 3] = headColor[0] * fade;
    trailCol[k * 3 + 1] = headColor[1] * fade;
    trailCol[k * 3 + 2] = headColor[2] * fade;
  }
  objs.trailLine.geometry.attributes.position.needsUpdate = true;
  objs.trailLine.geometry.attributes.color.needsUpdate = true;

  // Dynamic Telemetry Vectors (B_orb, Sun, ω_bi, m_mtq)
  if (state.layers.vectors) {
    objs.vecBOrb.update(_vBOrb, 2.05);
    if (inEclipse) {
      objs.vecSunOrb.group.visible = false;
    } else {
      objs.vecSunOrb.update(_vSunOrb, 2.15);
    }

    _vWBi.set(snap.w_bi_rad_s[0], snap.w_bi_rad_s[1], snap.w_bi_rad_s[2]);
    _vMtq.set(snap.m_mtq_Am2[0], snap.m_mtq_Am2[1], snap.m_mtq_Am2[2]);
    const wNorm = _vWBi.length();
    const mNorm = _vMtq.length();
    const wLen = wNorm > 4e-3 ? 0.90 + 1.15 * Math.min(1, Math.pow(wNorm / 0.10, 0.45)) : 0;
    const mLen = mNorm > 5e-4 ? 0.88 + 1.12 * Math.min(1, Math.pow(mNorm / 0.02, 0.45)) : 0;
    objs.vecOmega.update(_vWBi, wLen);
    objs.vecMtq.update(_vMtq, mLen);

    dom.legCtrlW.classList.toggle('hidden', wLen <= 0);
    dom.legCtrlM.classList.toggle('hidden', mLen <= 0);
  } else {
    objs.vecBOrb.group.visible = false;
    objs.vecSunOrb.group.visible = false;
    objs.vecOmega.group.visible = false;
    objs.vecMtq.group.visible = false;
  }

  dom.legTarget.classList.toggle('hidden', !hasTarget);

  // 3) Scene 2: Rotating Textured ECI Earth + Dipole + Umbra + CubeSat
  if (objs.earthEcefGroup) {
    objs.earthEcefGroup.rotation.z = snap.gmst_rad;
  }

  _qBody2Eci.multiplyQuaternions(_qOrb2Eci, _qA);
  objs.cubeSatEci.root.position.copy(_vPos);
  objs.cubeSatEci.root.quaternion.copy(_qBody2Eci);
  objs.satBeacon.position.copy(_vPos);

  _vA.copy(_vPos).normalize();
  const surfPt = _vB.copy(_vA).multiplyScalar(state.pre.R_E * 1.004);
  const beamPos = objs.nadirBeam.geometry.attributes.position.array;
  beamPos[0] = _vPos.x;
  beamPos[1] = _vPos.y;
  beamPos[2] = _vPos.z;
  beamPos[3] = surfPt.x;
  beamPos[4] = surfPt.y;
  beamPos[5] = surfPt.z;
  objs.nadirBeam.geometry.attributes.position.needsUpdate = true;

  objs.swathRing.position.copy(surfPt);
  objs.swathRing.quaternion.setFromUnitVectors(_vZAxis, _vA);

  // Phase 7: Real-Time Deforming 3D Osculating Orbit, Ap/Pe Markers, Target Circle & Flown Trail
  updateLiveOsculatingOrbitVisual(snap, false);

  // 4) Update Top Bar Badges & Clock
  dom.missionClock.textContent = formatMET(snap.t);
  dom.liveTimeReadout.textContent = `t = ${snap.t.toFixed(1)} s`;

  if (inEclipse) {
    dom.orbitStatusPill.textContent = '● ECLIPSE';
    dom.orbitStatusPill.className = 'status-pill pill-eclipse';
  } else {
    dom.orbitStatusPill.textContent = '☀ SUNLIT';
    dom.orbitStatusPill.className = 'status-pill pill-sunlit';
  }

  // Star Tracker Badge + Cockpit Micro-Note
  if (snap.st_valid) {
    const arcsec = Math.round(snap.att_err_deg * 3600);
    dom.liveStPill.textContent = `★ ST LOCK · ${arcsec}"`;
    dom.liveStPill.className = 'status-pill pill-st-lock';
    dom.cockpitStStatus.textContent = `ST LOCKED (-Z_B clear of Sun/Earth/Rate) · MEKF ${arcsec}"`;
  } else {
    const reasonShort =
      snap.st_blind_reason && snap.st_blind_reason.startsWith('RATE')
        ? 'RATE'
        : snap.st_blind_reason === 'EARTH LIMB'
        ? 'EARTH'
        : snap.st_blind_reason === 'SUN KOZ'
        ? 'SUN'
        : snap.st_blind_reason || 'BLIND';
    dom.liveStPill.textContent = `✕ ST BLIND · ${reasonShort}`;
    dom.liveStPill.className = 'status-pill pill-st-blind';
    dom.cockpitStStatus.textContent = `ST BLIND (${snap.st_blind_reason || 'KOZ'}) · Gyro+Mag+DSS`;
  }

  // FDI Status Badge + Axis Isolation Pills + Pane Alarm Banner
  const ctrl = state.liveEngine.controls;
  const fFlags = snap.fault_flags;
  const anyDet = fFlags[0] > 0.5 || fFlags[1] > 0.5 || fFlags[2] > 0.5;
  const injected = [ctrl.faults.x !== 'none', ctrl.faults.y !== 'none', ctrl.faults.z !== 'none'];
  const anyInj = injected[0] || injected[1] || injected[2];
  const axNames = ['X', 'Y', 'Z'];
  const isoNames = [];
  const injNames = [];

  for (let ax = 0; ax < 3; ax++) {
    const pill = dom.liveFdiAxes[ax];
    if (fFlags[ax] > 0.5) {
      isoNames.push(axNames[ax]);
      pill.textContent = `${axNames[ax]} · ISOL`;
      pill.className = 'axis-pill isolated';
    } else if (injected[ax]) {
      injNames.push(axNames[ax]);
      pill.textContent = `${axNames[ax]} · FAULT`;
      pill.className = 'axis-pill warn';
    } else {
      pill.textContent = `${axNames[ax]} · OK`;
      pill.className = 'axis-pill ok';
    }
  }

  if (!ctrl.fdiEnabled) {
    dom.liveFdiPill.textContent = anyInj ? '⚠ FDI OFF · UNPROT' : '⚠ FDI OFF';
    dom.liveFdiPill.className = 'status-pill pill-fdi-off';
  } else if (anyDet) {
    dom.liveFdiPill.textContent = `⚠ FAULT ISOL (${isoNames.join(',')})`;
    dom.liveFdiPill.className = 'status-pill pill-fdi-fault';
  } else {
    dom.liveFdiPill.textContent = '✓ FDI OK';
    dom.liveFdiPill.className = 'status-pill pill-fdi-ok';
  }

  // Active FSW Backend Badge + SIL Stats Box
  if (snap.fsw_backend === 'C99 SIL') {
    const usStr = snap.c99_us > 0 ? `${snap.c99_us.toFixed(1)} μs` : 'ACTIVE';
    dom.liveFswPill.textContent = `ANSI C99 SIL · ${usStr}`;
    dom.liveFswPill.className = 'status-pill pill-fsw-c99';
    dom.silUsVal.textContent = snap.c99_us > 0 ? `${snap.c99_us.toFixed(2)} μs` : 'running';
    dom.silDiffVal.textContent =
      snap.sil_diff_max === 0 ? '0.00e+0' : snap.sil_diff_max.toExponential(2);
  } else {
    dom.liveFswPill.textContent = 'JS FLOAT64';
    dom.liveFswPill.className = 'status-pill pill-fsw-js';
    dom.silUsVal.textContent = ctrl.useC99Sil ? 'fallback' : '-- μs';
    dom.silDiffVal.textContent = '--';
  }

  // Orbit Pane Top-Right Mode Badge, Burn HUD Pill & Fault Banner
  const modeLabelMap = {
    free: 'FREE DRIFT (NO TORQUE)',
    bdot: 'B-DOT DETUMBLE',
    nadir: 'NADIR LOCK · RW + MTQ',
    custom: `CUSTOM RPY [${ctrl.targetEulerDeg[0]}°, ${ctrl.targetEulerDeg[1]}°, ${ctrl.targetEulerDeg[2]}°]`,
  };
  dom.phaseBadge.classList.remove('hidden');
  dom.phaseBadge.textContent = modeLabelMap[snap.active_mode] || 'ADCS LIVE';
  dom.phaseBadge.className = `alert-badge ${
    snap.active_mode === 'bdot' ? 'phase-a' : hasTarget ? 'phase-b' : ''
  }`;

  // Phase 7: Left 3D HUD Burn / Slew Indicator Pill
  if (dom.burnBadge) {
    const isIon = propType === 'electric';
    const thrustN = Number.isFinite(snap.thrust_N) ? snap.thrust_N : 0;
    const alignErr = Number.isFinite(snap.burn_align_err_deg) ? snap.burn_align_err_deg : 0;
    if (throttle > 0.01 || gncState === 'BURN_ACTIVE') {
      const fStr = thrustN > 0 && thrustN < 0.1 ? `${(thrustN * 1000).toFixed(1)} mN` : `${thrustN.toFixed(2)} N`;
      dom.burnBadge.textContent = isIon ? `⚡ ION BURN · ${fStr}` : `🔥 BURN · ${fStr}`;
      dom.burnBadge.className = `alert-badge ${isIon ? 'burn-ion' : 'burn'}`;
    } else if (gncState === 'SLEW_TO_BURN') {
      dom.burnBadge.textContent = `↻ SLEW TO BURN · ${alignErr.toFixed(1)}°`;
      dom.burnBadge.className = 'alert-badge burn-slew';
    } else if (gncState === 'COAST' || gncState.startsWith('COAST')) {
      dom.burnBadge.textContent = `➜ ORBITAL COAST`;
      dom.burnBadge.className = 'alert-badge burn-coast';
    } else {
      dom.burnBadge.classList.add('hidden');
    }
  }

  // Phase 7: Right ECI Dramatic Atmospheric Re-Entry Alert Badge
  const liveAltKm = Number.isFinite(snap.alt_km)
    ? snap.alt_km
    : state.activeScenario?.orbit?.alt_km ?? ORBIT_CONSTANTS.ALT_KM ?? 512.0;
  if (dom.reentryBanner) {
    if (snap.reentry_active) {
      dom.reentryBanner.classList.remove('hidden');
      if (dom.reentryBannerText) {
        dom.reentryBannerText.textContent = `🔥 RE-ENTRY · ALT ${liveAltKm.toFixed(1)} km (< 120 km)`;
      }
    } else {
      dom.reentryBanner.classList.add('hidden');
    }
  }

  // Phase 7: Keep ECI Pane Title & Brand Subtitle live with osculating Altitude & Inclination
  const liveIncDeg = Number.isFinite(snap.inc_deg)
    ? snap.inc_deg
    : state.activeScenario?.orbit?.inc_deg ?? 83.0;
  const earthTitleStr = `ECI FRAME · LEO h = ${liveAltKm.toFixed(1)} km, i = ${liveIncDeg.toFixed(1)}°`;
  if (earthTitleStr !== state.liveLastEarthTitle) {
    state.liveLastEarthTitle = earthTitleStr;
    if (dom.earthPaneTitle) dom.earthPaneTitle.textContent = earthTitleStr;
    if (dom.brandSub) dom.brandSub.textContent = `LEO ${Math.round(liveAltKm)} KM · ${liveIncDeg.toFixed(1)}° INC`;
  }

  // Phase 7: Update Propulsion & Orbital GNC Cockpit Status Card
  updatePropulsionCockpitReadout(snap);

  if (anyDet || (anyInj && !ctrl.fdiEnabled)) {
    dom.faultBadge.classList.remove('hidden');
    dom.fdiBanner.classList.remove('hidden');
    if (anyDet) {
      dom.faultBadge.textContent = `⚠ MAG ${isoNames.join(',')} ISOLATED`;
      dom.faultBadge.className = 'alert-badge fault';
      dom.fdiBannerText.textContent = `FDI ISOLATED MAG ${isoNames.join(', ')} · NIS χ² = ${snap.nis_mag.toFixed(1)} · MEKF ERR ${formatErrCompact(snap.att_err_deg)}`;
    } else {
      dom.faultBadge.textContent = `⚠ NAIVE FAULT (${injNames.join(',')})`;
      dom.faultBadge.className = 'alert-badge fault-amber';
      dom.fdiBannerText.textContent = `FDI PROTECTION OFF — MAG ${injNames.join(', ')} CORRUPTING MEKF · ERR ${snap.att_err_deg.toFixed(2)}° · NIS ${snap.nis_mag.toFixed(1)}`;
    }
  } else {
    dom.faultBadge.classList.add('hidden');
    dom.fdiBanner.classList.add('hidden');
  }

  // 5) Bottom Live Telemetry Strip
  const latS = `${snap.lat_deg >= 0 ? '+' : ''}${snap.lat_deg.toFixed(2)}°`;
  const lonS = `${snap.lon_deg >= 0 ? '+' : ''}${snap.lon_deg.toFixed(2)}°`;
  dom.valLatLon.textContent = `${latS} / ${lonS}`;
  dom.valAltB.textContent = `${liveAltKm.toFixed(1)} km · ${snap.B_mag_uT.toFixed(1)} μT`;

  const tgtStr = hasTarget ? formatErrCompact(snap.target_err_deg) : '—';
  const estStr = formatErrCompact(snap.att_err_deg);
  dom.valLiveErr.textContent = `${tgtStr} / ${estStr}`;
  dom.valLiveOmega.textContent = `${snap.w_norm_deg_s.toFixed(3)} °/s`;
  dom.valLiveBias.textContent = `[${snap.bm_hat_uT[0].toFixed(2)}, ${snap.bm_hat_uT[1].toFixed(2)}, ${snap.bm_hat_uT[2].toFixed(2)}]`;
  dom.valLiveNis.textContent = `NIS ${snap.nis_mag < 100 ? snap.nis_mag.toFixed(1) : snap.nis_mag.toFixed(0)}`;

  // RW Momentum bars (scale smoothly up to active scenario's rw_h_max_mNms)
  const rwCap = snap.rw_h_max_mNms || state.activeScenario?.actuators?.rw_h_max_mNms || 15.0;
  const hMax = Math.max(2.0, Math.abs(hRw[0]), Math.abs(hRw[1]), Math.abs(hRw[2]) * 1.15);
  updateRwMiniBars(dom.liveRwBars, dom.liveRwVals, hRw, Math.min(rwCap, hMax));

  // Chart header readouts
  dom.chartLeftReadout.textContent = `Tgt ${tgtStr} | MEKF ${estStr}`;
  if (state.liveRightChart === 'rate') {
    const hNorm = Math.hypot(hRw[0], hRw[1], hRw[2]);
    dom.chartRightReadout.textContent = `‖ω‖ ${snap.w_norm_deg_s.toFixed(2)}°/s | |h| ${hNorm.toFixed(2)} mN·m·s`;
  } else if (state.liveRightChart === 'orbit') {
    const apKm = Number.isFinite(snap.apogee_km) ? snap.apogee_km : liveAltKm;
    const peKm = Number.isFinite(snap.perigee_km) ? snap.perigee_km : liveAltKm;
    const dvUsed = Number.isFinite(snap.dv_used_m_s) ? snap.dv_used_m_s : 0;
    dom.chartRightReadout.textContent = `Alt ${liveAltKm.toFixed(1)} | Ap/Pe ${apKm.toFixed(1)}/${peKm.toFixed(1)} km | Δv ${dvUsed.toFixed(1)} m/s`;
  } else {
    dom.chartRightReadout.textContent = `bm̂ = [${snap.bm_hat_uT[0].toFixed(2)}, ${snap.bm_hat_uT[1].toFixed(2)}, ${snap.bm_hat_uT[2].toFixed(2)}] μT`;
  }

  // 6) Redraw Live Scrolling 300 s Charts
  renderLiveCharts(snap);
}

function updatePropulsionCockpitReadout(snap) {
  if (!snap || !dom.valGncState) return;
  const gnc = snap.gnc_state || 'IDLE';
  const propType = snap.propulsion_type || 'chemical';
  const isIon = propType === 'electric';
  const maneuver = snap.maneuver_mode || 'none';
  const throttle = Number.isFinite(snap.throttle) ? snap.throttle : 0;

  // GNC State Pill
  let pillCls = 'idle';
  let pillTxt = 'IDLE';
  if (snap.reentry_active || gnc === 'REENTRY') {
    pillCls = 'reentry';
    pillTxt = '🔥 RE-ENTRY';
  } else if (gnc === 'BURN_ACTIVE' || throttle > 0.01) {
    pillCls = isIon ? 'burn-ion' : 'burn';
    pillTxt = isIon ? '⚡ ION BURN' : '🔥 BURN ACTIVE';
  } else if (gnc === 'SLEW_TO_BURN') {
    pillCls = 'slew';
    pillTxt = '↻ SLEW TO BURN';
  } else if (gnc === 'COAST' || gnc.startsWith('COAST')) {
    pillCls = 'coast';
    pillTxt = gnc === 'COAST' ? '➜ COAST' : `➜ ${gnc.replace(/_/g, ' ')}`;
  } else if (gnc === 'COMPLETE') {
    pillCls = 'complete';
    pillTxt = '✓ COMPLETE';
  } else if (gnc === 'FUEL_EMPTY') {
    pillCls = 'empty';
    pillTxt = '✕ FUEL EMPTY';
  }
  dom.valGncState.className = `gnc-pill ${pillCls} mono`;
  dom.valGncState.textContent = pillTxt;

  // Burn Alignment Error vs Gate Tolerance
  const tolDeg = Number.isFinite(snap.burn_align_tol_deg)
    ? snap.burn_align_tol_deg
    : state.activeScenario?.propulsion?.burn_align_tol_deg ?? 2.0;
  const alignErr = snap.burn_align_err_deg;
  if (maneuver !== 'none' && Number.isFinite(alignErr)) {
    dom.valBurnAlign.textContent = `Align ${alignErr.toFixed(1)}° / ${tolDeg.toFixed(1)}°`;
    dom.valBurnAlign.className = `align-readout mono ${alignErr <= tolDeg ? 'ok' : 'slew'}`;
  } else {
    dom.valBurnAlign.textContent = `Align --° / ${tolDeg.toFixed(1)}°`;
    dom.valBurnAlign.className = 'align-readout mono';
  }

  // Live Orbital Elements & Δv / Thrust / Mass
  const altFallback = state.activeScenario?.orbit?.alt_km ?? 512.0;
  const apKm = Number.isFinite(snap.apogee_km) ? snap.apogee_km : altFallback;
  const peKm = Number.isFinite(snap.perigee_km) ? snap.perigee_km : altFallback;
  const ecc = Number.isFinite(snap.ecc) ? snap.ecc : 0;
  const incDeg = Number.isFinite(snap.inc_deg) ? snap.inc_deg : state.activeScenario?.orbit?.inc_deg ?? 83.0;
  const dvUsed = Number.isFinite(snap.dv_used_m_s) ? snap.dv_used_m_s : 0;
  const dvRem = Number.isFinite(snap.dv_rem_m_s) ? snap.dv_rem_m_s : 0;
  const thrustN = Number.isFinite(snap.thrust_N) ? snap.thrust_N : 0;
  const massKg = Number.isFinite(snap.m_kg) ? snap.m_kg : 1.35;

  dom.valOrbAppe.textContent = `${apKm.toFixed(1)} / ${peKm.toFixed(1)} km`;
  dom.valOrbEi.textContent = `${ecc.toFixed(4)} · ${incDeg.toFixed(2)}°`;
  dom.valOrbDv.textContent = `${dvUsed.toFixed(1)} / ${dvRem.toFixed(0)} m/s`;
  const fStr = thrustN > 0 && thrustN < 0.1 ? `${(thrustN * 1000).toFixed(1)} mN` : `${thrustN.toFixed(2)} N`;
  dom.valOrbTm.textContent = `${fStr} · ${massKg.toFixed(2)} kg`;

  // Animated Propellant Fuel Gauge
  const mProp = Number.isFinite(snap.m_prop_kg) ? snap.m_prop_kg : 0.35;
  const mPropMax = Number.isFinite(snap.m_prop_max_kg) && snap.m_prop_max_kg > 0 ? snap.m_prop_max_kg : 0.35;
  const fuelPct = Number.isFinite(snap.fuel_pct) ? snap.fuel_pct : (mProp / mPropMax) * 100;
  const clampedPct = Math.max(0, Math.min(100, fuelPct));
  dom.valFuelText.textContent = `${clampedPct.toFixed(1)}% · ${mProp.toFixed(3)} kg`;
  dom.propFuelBar.style.width = `${clampedPct.toFixed(1)}%`;
  dom.propFuelBar.className = `fuel-fill${clampedPct < 15 ? ' critical' : clampedPct < 35 ? ' low' : ''}`;

  // Keep engine & maneuver toggle buttons synchronized if GNC auto-switched (e.g. Ion Spiral)
  if (dom.propEngineToggle) {
    for (const btn of dom.propEngineToggle.querySelectorAll('.prop-eng-btn')) {
      btn.classList.toggle('active', btn.dataset.propType === propType);
    }
  }
  if (dom.propManeuverGrid) {
    for (const btn of dom.propManeuverGrid.querySelectorAll('.man-btn')) {
      btn.classList.toggle('active', btn.dataset.maneuver === maneuver);
    }
  }
  if (dom.propManualChips) {
    for (const btn of dom.propManualChips.querySelectorAll('.man-chip')) {
      btn.classList.toggle('active', btn.dataset.maneuver === maneuver);
    }
  }
}

// ============================================================================
// Live Rolling 300 s High-DPI Telemetry Charts
// ============================================================================
function drawLiveChart(canvas, history, spec) {
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;

  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.round(rect.width * dpr);
  const h = Math.round(rect.height * dpr);
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }

  const ctx = canvas.getContext('2d');
  ctx.save();
  ctx.scale(dpr, dpr);

  const W = rect.width;
  const H = rect.height;
  const padL = 38;
  const padR = 18;
  const padT = 8;
  const padB = 16;
  const plotW = Math.max(10, W - padL - padR);
  const plotH = Math.max(10, H - padT - padB);

  const n = history.length;
  const lastT = n > 0 ? history[n - 1].t : 0;
  const tEnd = Math.max(30, lastT);
  const tStart = Math.max(0, tEnd - 300);
  const tSpan = Math.max(1, tEnd - tStart);

  const xOf = (tVal) => padL + ((tVal - tStart) / tSpan) * plotW;
  const yOf = (val) => {
    let norm;
    if (spec.log) {
      const lv = Math.log10(Math.max(spec.yMin, val));
      const lMin = Math.log10(spec.yMin);
      const lMax = Math.log10(spec.yMax);
      norm = (lv - lMin) / (lMax - lMin);
    } else {
      norm = (val - spec.yMin) / Math.max(1e-9, spec.yMax - spec.yMin);
    }
    norm = Math.max(0, Math.min(1, norm));
    return padT + plotH * (1 - norm);
  };

  ctx.clearRect(0, 0, W, H);

  // 1) Shaded Eclipse, Fault & Burn Intervals along rolling timeline
  if (n > 1) {
    let eStart = null;
    let fStart = null;
    let bStart = null;
    for (let i = 0; i < n; i++) {
      const pt = history[i];
      if (pt.in_eclipse && eStart === null) eStart = pt.t;
      if ((!pt.in_eclipse || i === n - 1) && eStart !== null) {
        const x0 = Math.max(padL, xOf(eStart));
        const x1 = Math.min(padL + plotW, xOf(pt.t));
        if (x1 > x0) {
          ctx.fillStyle = 'rgba(59, 130, 246, 0.16)';
          ctx.fillRect(x0, padT, x1 - x0, plotH);
        }
        eStart = null;
      }

      if (pt.any_fault && fStart === null) fStart = pt.t;
      if ((!pt.any_fault || i === n - 1) && fStart !== null) {
        const x0 = Math.max(padL, xOf(fStart));
        const x1 = Math.min(padL + plotW, xOf(pt.t));
        if (x1 > x0) {
          ctx.fillStyle = 'rgba(239, 68, 68, 0.18)';
          ctx.fillRect(x0, padT, x1 - x0, plotH);
        }
        fStart = null;
      }

      if (spec.showBurnBands) {
        const isBurn = (pt.throttle || 0) > 0.01;
        if (isBurn && bStart === null) bStart = pt.t;
        if ((!isBurn || i === n - 1) && bStart !== null) {
          const x0 = Math.max(padL, xOf(bStart));
          const x1 = Math.min(padL + plotW, xOf(pt.t));
          if (x1 > x0) {
            ctx.fillStyle = 'rgba(251, 146, 60, 0.20)';
            ctx.fillRect(x0, padT, x1 - x0, plotH);
          }
          bStart = null;
        }
      }
    }
  }

  // 2) Horizontal Gridlines & Y Labels
  ctx.font = '500 8.5px "SF Mono", Menlo, monospace';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (const tick of spec.yTicks) {
    if (tick < spec.yMin || tick > spec.yMax) continue;
    const y = yOf(tick);
    ctx.strokeStyle = 'rgba(148, 186, 255, 0.11)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(padL + plotW, y);
    ctx.stroke();

    ctx.fillStyle = '#738dad';
    ctx.fillText(spec.yFormat ? spec.yFormat(tick) : String(tick), padL - 4, y);
  }

  // 3) X-axis Time Labels (4 evenly spaced ticks, unclipped)
  ctx.textBaseline = 'top';
  for (let k = 0; k <= 3; k++) {
    const tv = tStart + (k / 3) * tSpan;
    const x = xOf(tv);
    ctx.strokeStyle = 'rgba(148, 186, 255, 0.08)';
    ctx.beginPath();
    ctx.moveTo(x, padT);
    ctx.lineTo(x, padT + plotH);
    ctx.stroke();
    ctx.fillStyle = '#627c9e';
    const lbl = `${Math.round(tv)}s`;
    if (k === 0) {
      ctx.textAlign = 'left';
      ctx.fillText(lbl, x, padT + plotH + 3);
    } else if (k === 3) {
      ctx.textAlign = 'right';
      ctx.fillText(lbl, x + 6, padT + plotH + 3);
    } else {
      ctx.textAlign = 'center';
      ctx.fillText(lbl, x, padT + plotH + 3);
    }
  }

  // 4) Optional Dashed Horizontal Reference Lines
  if (spec.hRefs) {
    ctx.save();
    ctx.setLineDash([3, 3]);
    for (const ref of spec.hRefs) {
      if (ref.val < spec.yMin || ref.val > spec.yMax) continue;
      const y = yOf(ref.val);
      ctx.strokeStyle = ref.color;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();
      if (ref.label) {
        ctx.fillStyle = ref.color;
        ctx.font = '600 7.5px "SF Mono", Menlo, monospace';
        ctx.textAlign = 'left';
        ctx.textBaseline = 'bottom';
        ctx.fillText(ref.label, padL + 3, y - 1);
      }
    }
    ctx.restore();
  }

  // 5) Rolling Series Traces + Live Head Dot
  if (n > 0) {
    for (const ser of spec.series) {
      ctx.save();
      ctx.strokeStyle = ser.color;
      ctx.lineWidth = ser.width || 1.7;
      if (ser.dashed) ctx.setLineDash([4, 3]);
      ctx.beginPath();
      for (let i = 0; i < n; i++) {
        const x = xOf(history[i].t);
        const y = yOf(ser.get(history[i]));
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();

      // Current head point
      const lastPt = history[n - 1];
      const cx = xOf(lastPt.t);
      const cy = yOf(ser.get(lastPt));
      ctx.fillStyle = ser.color;
      ctx.beginPath();
      ctx.arc(cx, cy, 3.0, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#030711';
      ctx.lineWidth = 1;
      ctx.stroke();
    }
  }

  // 6) Compact Top-Right Inline Legend
  if (spec.series.length > 0) {
    let lx = padL + plotW - 4;
    ctx.font = '600 8.5px "SF Mono", Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'top';
    for (let si = spec.series.length - 1; si >= 0; si--) {
      const ser = spec.series[si];
      if (!ser.label) continue;
      ctx.fillStyle = ser.color;
      ctx.fillText(ser.label, lx, padT + 1);
      lx -= ctx.measureText(ser.label).width + 10;
    }
  }

  ctx.restore();
}

function renderLiveCharts(snap) {
  if (!state.liveEngine) return;
  const hist = state.liveEngine.getHistory();
  const hasTarget = snap.active_mode === 'nadir' || snap.active_mode === 'custom';

  // Left Chart: Pointing Error & MEKF Estimation Error [deg] (Log)
  drawLiveChart(dom.chartLeftCanvas, hist, {
    log: true,
    yMin: 0.002,
    yMax: 180,
    yTicks: [0.01, 0.1, 1, 10, 100],
    yFormat: (v) => (v < 1 ? String(v) : `${v}°`),
    hRefs: [
      { val: 0.1, color: 'rgba(56, 189, 248, 0.45)', label: '0.1°' },
      { val: 0.01, color: 'rgba(52, 211, 153, 0.48)', label: '36"' },
    ],
    series: [
      {
        label: hasTarget ? 'Target' : 'Nadir',
        color: hasTarget ? '#a78bfa' : 'rgba(167, 139, 250, 0.45)',
        width: hasTarget ? 1.8 : 1.2,
        dashed: !hasTarget,
        get: (p) => Math.max(0.002, p.target_err_deg),
      },
      {
        label: 'MEKF Est',
        color: '#34d399',
        width: 1.8,
        get: (p) => Math.max(0.002, p.att_err_deg),
      },
    ],
  });

  // Right Chart: Switchable [Body Rate & RW] vs [Online Mag Bias] vs [Orbit Alt & Δv]
  if (state.liveRightChart === 'rate') {
    let maxVal = 3.5;
    for (let i = 0; i < hist.length; i++) {
      if (hist[i].w_norm_deg_s > maxVal) maxVal = hist[i].w_norm_deg_s;
      if (hist[i].h_rw_norm > maxVal) maxVal = hist[i].h_rw_norm;
    }
    const yMax = Math.ceil(maxVal * 1.15);
    const step = yMax <= 4 ? 1 : yMax <= 8 ? 2 : yMax <= 16 ? 4 : 5;
    const ticks = [];
    for (let v = 0; v <= yMax; v += step) ticks.push(v);

    const slewLim = state.activeScenario?.control_estimation?.slew_w_max_deg_s ?? 2.5;
    drawLiveChart(dom.chartRightCanvas, hist, {
      log: false,
      yMin: 0,
      yMax,
      yTicks: ticks,
      yFormat: (v) => `${v}`,
      hRefs: [{ val: slewLim, color: 'rgba(251, 191, 36, 0.48)', label: `${slewLim.toFixed(1)}°/s ST` }],
      series: [
        { label: '‖ω‖ °/s', color: '#fb923c', width: 1.8, get: (p) => p.w_norm_deg_s },
        { label: '|h_rw| mNms', color: '#38bdf8', width: 1.4, get: (p) => p.h_rw_norm },
      ],
    });
  } else if (state.liveRightChart === 'orbit') {
    const defAlt = Number.isFinite(snap?.alt_km) ? snap.alt_km : 512.0;
    let lo = defAlt;
    let hi = defAlt;
    for (let i = 0; i < hist.length; i++) {
      const p = hist[i];
      const a = Number.isFinite(p.alt_km) ? p.alt_km : defAlt;
      const ap = Number.isFinite(p.apogee_km) ? p.apogee_km : a;
      const pe = Number.isFinite(p.perigee_km) ? p.perigee_km : a;
      lo = Math.min(lo, a, pe);
      hi = Math.max(hi, a, ap);
    }
    const span = Math.max(24, hi - lo);
    const pad = Math.max(8, span * 0.14);
    const yMin = Math.max(0, Math.floor((lo - pad) / 10) * 10);
    const yMax = Math.ceil((hi + pad) / 10) * 10;
    const rawStep = (yMax - yMin) / 4;
    const niceSteps = [5, 10, 20, 25, 50, 100, 200, 250];
    const step = niceSteps.find((s) => s >= rawStep) || 250;
    const ticks = [];
    for (let v = Math.ceil(yMin / step) * step; v <= yMax + 0.1; v += step) {
      ticks.push(Math.round(v));
    }

    const hRefs = [];
    if (yMin <= 130 && yMax >= 110) {
      hRefs.push({ val: 120, color: 'rgba(248, 113, 113, 0.70)', label: '120km RE-ENTRY' });
    }
    if (snap?.maneuver_mode === 'hohmann' && Number.isFinite(snap?.target_alt_km)) {
      hRefs.push({
        val: snap.target_alt_km,
        color: 'rgba(52, 211, 153, 0.62)',
        label: `TGT ${Math.round(snap.target_alt_km)}km`,
      });
    }

    drawLiveChart(dom.chartRightCanvas, hist, {
      log: false,
      showBurnBands: true,
      yMin,
      yMax,
      yTicks: ticks,
      yFormat: (v) => `${v}`,
      hRefs,
      series: [
        {
          label: 'Apogee',
          color: '#fbbf24',
          width: 1.5,
          dashed: true,
          get: (p) => (Number.isFinite(p.apogee_km) ? p.apogee_km : defAlt),
        },
        {
          label: 'Alt km',
          color: '#38bdf8',
          width: 1.9,
          get: (p) => (Number.isFinite(p.alt_km) ? p.alt_km : defAlt),
        },
        {
          label: 'Perigee',
          color: '#34d399',
          width: 1.5,
          dashed: true,
          get: (p) => (Number.isFinite(p.perigee_km) ? p.perigee_km : defAlt),
        },
      ],
    });
  } else {
    let yMin = -1;
    let yMax = 8.8;
    for (let i = 0; i < hist.length; i++) {
      const b = hist[i].bm_hat;
      for (let ax = 0; ax < 3; ax++) {
        if (b[ax] < yMin + 0.5) yMin = Math.floor(b[ax] - 1);
        if (b[ax] > yMax - 0.5) yMax = Math.ceil(b[ax] + 1);
      }
    }
    const ticks = yMax <= 10 ? [0, 3, 5, 6, 8] : [0, 5, 10, 15, 20, 25].filter((v) => v <= yMax);
    const trueBm = snap.bm_true_uT || [3, 5, 6];

    drawLiveChart(dom.chartRightCanvas, hist, {
      log: false,
      yMin,
      yMax,
      yTicks: ticks,
      yFormat: (v) => `${v}`,
      hRefs: [
        { val: trueBm[0], color: 'rgba(248, 113, 113, 0.45)' },
        { val: trueBm[1], color: 'rgba(52, 211, 153, 0.45)' },
        { val: trueBm[2], color: 'rgba(96, 165, 250, 0.45)' },
      ],
      series: [
        { label: 'bx', color: '#f87171', width: 1.5, get: (p) => p.bm_hat[0] },
        { label: 'by', color: '#34d399', width: 1.5, get: (p) => p.bm_hat[1] },
        { label: 'bz', color: '#60a5fa', width: 1.5, get: (p) => p.bm_hat[2] },
      ],
    });
  }
}

// ============================================================================
// MATLAB REPLAY: 3D Scene, HUD & Charts (100% Preserved from Phase 2/3)
// ============================================================================
function updateSimulationAtTime(simTime) {
  if (!state.loaded || !state.replayReady || state.engine !== 'replay') return;
  const data = state.data;
  const pre = state.pre;
  const { i0, i1, iNear, alpha, t } = getSampleFrame(simTime);

  const gmst = lerpNum(data.gmst_rad[i0], data.gmst_rad[i1], alpha);
  const lat = lerpNum(data.lat_deg[i0], data.lat_deg[i1], alpha);
  const lon = lerpLonDeg(data.lon_deg[i0], data.lon_deg[i1], alpha);
  const bMag = lerpNum(data.B_mag_uT[i0], data.B_mag_uT[i1], alpha);
  const inEclipse = data.in_eclipse[iNear] === 1;

  _vPos.lerpVectors(pre.rEciScene[i0], pre.rEciScene[i1], alpha);
  _vBOrb.lerpVectors(pre.bOrb[i0], pre.bOrb[i1], alpha).normalize();
  _vSunOrb.lerpVectors(pre.sunOrb[i0], pre.sunOrb[i1], alpha).normalize();
  _qOrb2Eci.slerpQuaternions(pre.qOrb2Eci[i0], pre.qOrb2Eci[i1], alpha);

  if (state.mode === 2) {
    _qA.slerpQuaternions(pre.qM2Ctrl[i0], pre.qM2Ctrl[i1], alpha);
    _qRef.identity();
    objs.naiveCage.group.visible = false;
  } else {
    _qA.slerpQuaternions(pre.qM1True[i0], pre.qM1True[i1], alpha);
    _qRef.slerpQuaternions(pre.qM1Mekf[i0], pre.qM1Mekf[i1], alpha);

    if (state.mode === 3 && state.layers.wireframe) {
      const errNaive = lerpNum(data.mode3_fdi.err_naive_deg[i0], data.mode3_fdi.err_naive_deg[i1], alpha);
      if (errNaive > 2.0) {
        objs.naiveCage.group.visible = true;
        _qNaiveErr.setFromAxisAngle(_vErrAxis, THREE.MathUtils.degToRad(errNaive));
        objs.naiveCage.group.quaternion.copy(_qA).multiply(_qNaiveErr);
      } else {
        objs.naiveCage.group.visible = false;
      }
    } else {
      objs.naiveCage.group.visible = false;
    }
  }

  objs.cubeSatOrbit.root.quaternion.copy(_qA);
  objs.refCage.group.quaternion.copy(_qRef);
  objs.refCage.group.visible = state.layers.wireframe;
  objs.targetCage.group.visible = false;
  if (objs.cubeSatOrbit.stCone) objs.cubeSatOrbit.stCone.visible = false;
  updateCubeSatThruster(objs.cubeSatOrbit, 0, 'chemical', 0);
  updateCubeSatThruster(objs.cubeSatEci, 0, 'chemical', 0);
  if (dom.burnBadge) dom.burnBadge.classList.add('hidden');
  if (dom.reentryBanner) dom.reentryBanner.classList.add('hidden');

  if (state.mode === 2 && state.playing) {
    const h0 = data.mode2_ctrl.h_rw_mNms[i0];
    const h1 = data.mode2_ctrl.h_rw_mNms[i1];
    objs.cubeSatOrbit.rwMeshes[0].rotation.y += lerpNum(h0[2], h1[2], alpha) * 0.65;
    objs.cubeSatOrbit.rwMeshes[1].rotation.y += lerpNum(h0[0], h1[0], alpha) * 0.65;
    objs.cubeSatOrbit.rwMeshes[2].rotation.y += lerpNum(h0[1], h1[1], alpha) * 0.65;
  }

  objs.sunLightOrbit.position.copy(_vSunOrb).multiplyScalar(14);
  objs.sunLightOrbit.intensity = inEclipse ? 0.25 : 3.35;
  objs.earthshineLightOrbit.intensity = inEclipse ? 1.35 : 0.95;

  if (objs.earthBackdropPivot) {
    _qEci2Orb.copy(_qOrb2Eci).invert();
    _qGmst.setFromAxisAngle(_vZAxis, gmst);
    objs.earthBackdropPivot.quaternion.copy(_qEci2Orb).multiply(_qGmst);
    objs.earthBackdropSurfMat.uniforms.uSunDir.value.copy(_vSunOrb);
    objs.earthBackdropAtmoMat.uniforms.uSunDir.value.copy(_vSunOrb);
  }

  const tipSrc = state.mode === 2 ? pre.zTipM2 : pre.zTipM1;
  const startIdx = Math.max(0, i0 - TRAIL_SAMPLES + 2);
  const trailPos = objs.trailPositions;
  const trailCol = objs.trailColors;
  const headColor = state.mode === 2 ? [0.22, 0.85, 0.98] : [0.98, 0.75, 0.16];

  _vB.set(0, 0, 1.48).applyQuaternion(_qA);
  const available = i0 - startIdx + 1;
  for (let k = 0; k < TRAIL_SAMPLES; k++) {
    const frac = k / (TRAIL_SAMPLES - 1);
    const fade = Math.pow(frac, 2.2);
    let px, py, pz;
    if (k === TRAIL_SAMPLES - 1) {
      px = _vB.x;
      py = _vB.y;
      pz = _vB.z;
    } else {
      const samplePos = startIdx + Math.floor(frac * Math.max(0, available - 1));
      const pt = tipSrc[Math.min(tipSrc.length - 1, Math.max(0, samplePos))];
      px = pt.x;
      py = pt.y;
      pz = pt.z;
    }
    trailPos[k * 3] = px;
    trailPos[k * 3 + 1] = py;
    trailPos[k * 3 + 2] = pz;

    trailCol[k * 3] = headColor[0] * fade;
    trailCol[k * 3 + 1] = headColor[1] * fade;
    trailCol[k * 3 + 2] = headColor[2] * fade;
  }
  objs.trailLine.geometry.attributes.position.needsUpdate = true;
  objs.trailLine.geometry.attributes.color.needsUpdate = true;

  if (state.layers.vectors) {
    objs.vecBOrb.update(_vBOrb, 2.05);
    if (inEclipse) {
      objs.vecSunOrb.group.visible = false;
    } else {
      objs.vecSunOrb.update(_vSunOrb, 2.15);
    }

    if (state.mode === 2) {
      _vWBi.lerpVectors(pre.wBi[i0], pre.wBi[i1], alpha);
      _vMtq.lerpVectors(pre.mMtq[i0], pre.mMtq[i1], alpha);
      const wNorm = _vWBi.length();
      const mNorm = _vMtq.length();
      const wLen = wNorm > 2e-3 ? 0.92 + 1.15 * Math.min(1, Math.pow(wNorm / 0.10, 0.45)) : 0;
      const mLen = mNorm > 5e-4 ? 0.88 + 1.12 * Math.min(1, Math.pow(mNorm / 0.016, 0.45)) : 0;
      objs.vecOmega.update(_vWBi, wLen);
      objs.vecMtq.update(_vMtq, mLen);
    } else {
      objs.vecOmega.group.visible = false;
      objs.vecMtq.group.visible = false;
    }
  } else {
    objs.vecBOrb.group.visible = false;
    objs.vecSunOrb.group.visible = false;
    objs.vecOmega.group.visible = false;
    objs.vecMtq.group.visible = false;
  }

  if (objs.earthEcefGroup) {
    objs.earthEcefGroup.rotation.z = gmst;
  }

  _qBody2Eci.multiplyQuaternions(_qOrb2Eci, _qA);
  objs.cubeSatEci.root.position.copy(_vPos);
  objs.cubeSatEci.root.quaternion.copy(_qBody2Eci);
  objs.satBeacon.position.copy(_vPos);

  _vA.copy(_vPos).normalize();
  const surfPt = _vB.copy(_vA).multiplyScalar(pre.R_E * 1.004);
  const beamPos = objs.nadirBeam.geometry.attributes.position.array;
  beamPos[0] = _vPos.x;
  beamPos[1] = _vPos.y;
  beamPos[2] = _vPos.z;
  beamPos[3] = surfPt.x;
  beamPos[4] = surfPt.y;
  beamPos[5] = surfPt.z;
  objs.nadirBeam.geometry.attributes.position.needsUpdate = true;

  objs.swathRing.position.copy(surfPt);
  objs.swathRing.quaternion.setFromUnitVectors(_vZAxis, _vA);

  dom.missionClock.textContent = formatMET(t);
  dom.timeCurrent.textContent = t.toFixed(1);
  if (document.activeElement !== dom.scrubber) {
    dom.scrubber.value = String(t);
  }

  if (inEclipse) {
    dom.orbitStatusPill.textContent = '● ECLIPSE';
    dom.orbitStatusPill.className = 'status-pill pill-eclipse';
  } else {
    dom.orbitStatusPill.textContent = '☀ SUNLIT';
    dom.orbitStatusPill.className = 'status-pill pill-sunlit';
  }

  const latS = `${lat >= 0 ? '+' : ''}${lat.toFixed(2)}°`;
  const lonS = `${lon >= 0 ? '+' : ''}${lon.toFixed(2)}°`;
  dom.valLatLon.textContent = `${latS} / ${lonS}`;
  const altKm = data.meta?.alt_km ?? 512.0;
  dom.valAltB.textContent = `${altKm.toFixed(1)} km · ${bMag.toFixed(1)} μT`;

  if (state.mode === 1) {
    const err = lerpNum(
      data.mode1_mekf.err_att_deg?.[i0] ?? data.mode1_mekf.err_deg[i0],
      data.mode1_mekf.err_att_deg?.[i1] ?? data.mode1_mekf.err_deg[i1],
      alpha
    );
    const b0 = data.mode1_mekf.bm_hat_uT[i0];
    const b1 = data.mode1_mekf.bm_hat_uT[i1];
    const bx = lerpNum(b0[0], b1[0], alpha);
    const by = lerpNum(b0[1], b1[1], alpha);
    const bz = lerpNum(b0[2], b1[2], alpha);

    dom.valM1Err.textContent = `${err.toFixed(3)}°`;
    dom.valM1Bias.textContent = `[${bx.toFixed(2)}, ${by.toFixed(2)}, ${bz.toFixed(2)}]`;
    if (inEclipse) {
      dom.valM1Status.textContent = 'GYRO+MAG (ECLIPSE)';
      dom.valM1Status.className = 'tele-val mono text-gold';
    } else if (err < 1.0) {
      dom.valM1Status.textContent = 'LOCKED (<1°)';
      dom.valM1Status.className = 'tele-val mono text-emerald';
    } else {
      dom.valM1Status.textContent = 'CONVERGING';
      dom.valM1Status.className = 'tele-val mono text-cyan';
    }
    dom.chartLeftReadout.textContent = `err = ${err.toFixed(3)}°`;
    dom.chartRightReadout.textContent = `bm̂ = [${bx.toFixed(2)}, ${by.toFixed(2)}, ${bz.toFixed(2)}] μT`;
    dom.phaseBadge.classList.add('hidden');
    dom.faultBadge.classList.add('hidden');
    dom.fdiBanner.classList.add('hidden');
  } else if (state.mode === 2) {
    const phase = data.mode2_ctrl.phase[iNear];
    const wDeg = lerpNum(data.mode2_ctrl.w_norm_deg_s[i0], data.mode2_ctrl.w_norm_deg_s[i1], alpha);
    const nErr = lerpNum(data.mode2_ctrl.nadir_err_deg[i0], data.mode2_ctrl.nadir_err_deg[i1], alpha);
    const mtqNorm = _vMtq.length();
    const h0 = data.mode2_ctrl.h_rw_mNms[i0];
    const h1 = data.mode2_ctrl.h_rw_mNms[i1];

    const isPhaseB = phase >= 2;
    dom.valM2Phase.textContent = isPhaseB ? 'PHASE B · NADIR' : 'PHASE A · B-DOT';
    dom.valM2Phase.className = `tele-val mono ${isPhaseB ? 'text-emerald' : 'text-gold'}`;
    dom.valM2Omega.textContent = `${wDeg.toFixed(3)} °/s`;
    dom.valM2Err.textContent = `${nErr < 0.1 ? nErr.toFixed(4) : nErr.toFixed(2)}°`;
    dom.valM2Mtq.textContent = `${mtqNorm.toFixed(4)} A·m²`;

    for (let ax = 0; ax < 3; ax++) {
      const hv = lerpNum(h0[ax], h1[ax], alpha);
      const pct = Math.min(50, (Math.abs(hv) / pre.rwMax) * 50);
      const bar = dom.rwBars[ax];
      bar.style.width = `${pct.toFixed(1)}%`;
      bar.style.left = hv >= 0 ? '50%' : `${(50 - pct).toFixed(1)}%`;
      bar.style.background = hv >= 0 ? '#38bdf8' : '#a78bfa';
      dom.rwVals[ax].textContent = `${hv >= 0 ? '+' : ''}${hv.toFixed(3)}`;
    }

    dom.phaseBadge.classList.remove('hidden');
    dom.phaseBadge.textContent = isPhaseB ? 'PHASE B · RW NADIR LOCK' : 'PHASE A · B-DOT DETUMBLE';
    dom.phaseBadge.className = `alert-badge ${isPhaseB ? 'phase-b' : 'phase-a'}`;
    dom.faultBadge.classList.add('hidden');
    dom.fdiBanner.classList.add('hidden');

    dom.chartLeftReadout.textContent = `‖ω‖ = ${wDeg.toFixed(3)} °/s`;
    dom.chartRightReadout.textContent = `nadir = ${nErr < 0.1 ? nErr.toFixed(4) : nErr.toFixed(2)}°`;
  } else {
    const errNaive = lerpNum(data.mode3_fdi.err_naive_deg[i0], data.mode3_fdi.err_naive_deg[i1], alpha);
    const errFt = lerpNum(data.mode3_fdi.err_ft_deg[i0], data.mode3_fdi.err_ft_deg[i1], alpha);
    const nis = lerpNum(data.mode3_fdi.nis_ft[i0], data.mode3_fdi.nis_ft[i1], alpha);
    const trueMask = data.mode3_fdi.true_fault[iNear];
    const detMask = data.mode3_fdi.det_fault[iNear];

    dom.valM3Naive.textContent = `${errNaive.toFixed(2)}°`;
    dom.valM3Ft.textContent = `${errFt.toFixed(3)}°`;
    dom.valM3Nis.textContent = nis.toFixed(2);

    const axisNames = ['X', 'Y', 'Z'];
    let anyTrue = false;
    let anyDet = false;
    const isolatedList = [];

    for (let ax = 0; ax < 3; ax++) {
      const isT = trueMask[ax] > 0.5;
      const isD = detMask[ax] > 0.5;
      if (isT) anyTrue = true;
      if (isD) {
        anyDet = true;
        isolatedList.push(axisNames[ax]);
      }
      const pill = dom.fdiAxes[ax];
      if (isD) {
        pill.textContent = `${axisNames[ax]} · ISOL`;
        pill.className = 'axis-pill isolated';
      } else if (isT) {
        pill.textContent = `${axisNames[ax]} · FAULT`;
        pill.className = 'axis-pill warn';
      } else {
        pill.textContent = `${axisNames[ax]} · OK`;
        pill.className = 'axis-pill ok';
      }
    }

    const fw = (data.meta?.fault_windows || []).find((w) => t >= w.t_start && t <= w.t_end);
    dom.phaseBadge.classList.add('hidden');

    if (fw || anyTrue || anyDet) {
      const label = fw ? `${fw.id}: ${fw.name}` : `MAG FAULT (${isolatedList.join(',') || 'DETECT'})`;
      dom.valM3Status.textContent = fw ? `${fw.id} ISOLATED` : 'ISOLATING';
      dom.valM3Status.className = 'tele-val mono text-red';

      dom.faultBadge.classList.remove('hidden');
      dom.faultBadge.textContent = `⚠ ${label.toUpperCase()}`;
      dom.faultBadge.className = `alert-badge ${anyDet ? 'fault' : 'fault-amber'}`;

      dom.fdiBanner.classList.remove('hidden');
      dom.fdiBannerText.textContent = `${label} · ISOLATED AXIS: ${isolatedList.join(', ') || 'MONITORING'} · FDI ERR ${errFt.toFixed(2)}° vs NAIVE ${errNaive.toFixed(1)}°`;
    } else {
      dom.valM3Status.textContent = 'NOMINAL';
      dom.valM3Status.className = 'tele-val mono text-emerald';
      dom.faultBadge.classList.add('hidden');
      dom.fdiBanner.classList.add('hidden');
    }

    dom.chartLeftReadout.textContent = `Naive ${errNaive.toFixed(1)}° | FDI ${errFt.toFixed(2)}°`;
    dom.chartRightReadout.textContent = `NIS χ² = ${nis.toFixed(1)}`;
  }

  renderCharts(t);
}

// ============================================================================
// Replay High-DPI Synchronized Telemetry Charts (0..5400 s)
// ============================================================================
function drawChart(canvas, spec, curT) {
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;

  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.round(rect.width * dpr);
  const h = Math.round(rect.height * dpr);
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }

  const ctx = canvas.getContext('2d');
  ctx.save();
  ctx.scale(dpr, dpr);

  const W = rect.width;
  const H = rect.height;
  const padL = 38;
  const padR = 18;
  const padT = 8;
  const padB = 16;
  const plotW = Math.max(10, W - padL - padR);
  const plotH = Math.max(10, H - padT - padB);
  const tMax = state.duration;

  const xOf = (tVal) => padL + (tVal / tMax) * plotW;
  const yOf = (val) => {
    let norm;
    if (spec.log) {
      const lv = Math.log10(Math.max(spec.yMin, val));
      const lMin = Math.log10(spec.yMin);
      const lMax = Math.log10(spec.yMax);
      norm = (lv - lMin) / (lMax - lMin);
    } else {
      norm = (val - spec.yMin) / (spec.yMax - spec.yMin);
    }
    norm = Math.max(0, Math.min(1, norm));
    return padT + plotH * (1 - norm);
  };

  ctx.clearRect(0, 0, W, H);

  for (const [e0, e1] of state.pre.eclipseIntervals) {
    const x0 = xOf(e0);
    const x1 = xOf(e1);
    ctx.fillStyle = 'rgba(59, 130, 246, 0.14)';
    ctx.fillRect(x0, padT, x1 - x0, plotH);
    ctx.fillStyle = 'rgba(147, 197, 253, 0.55)';
    ctx.font = '600 8px "SF Mono", Menlo, monospace';
    ctx.textAlign = 'center';
    ctx.fillText('ECLIPSE', (x0 + x1) / 2, padT + 9);
  }

  if (spec.faultWindows) {
    for (const fw of spec.faultWindows) {
      const x0 = xOf(fw.t_start);
      const x1 = xOf(fw.t_end);
      ctx.fillStyle = 'rgba(239, 68, 68, 0.16)';
      ctx.fillRect(x0, padT, x1 - x0, plotH);
      ctx.strokeStyle = 'rgba(248, 113, 113, 0.45)';
      ctx.lineWidth = 1;
      ctx.strokeRect(x0 + 0.5, padT + 0.5, x1 - x0 - 1, plotH - 1);
      ctx.fillStyle = '#fca5a5';
      ctx.font = '700 8px "SF Mono", Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.fillText(fw.id, (x0 + x1) / 2, padT + 18);
    }
  }

  if (spec.vMarker !== undefined) {
    const xm = xOf(spec.vMarker);
    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = 'rgba(52, 211, 153, 0.72)';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(xm, padT);
    ctx.lineTo(xm, padT + plotH);
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = '#6ee7b7';
    ctx.font = '600 8px "SF Mono", Menlo, monospace';
    ctx.textAlign = 'left';
    ctx.fillText('SWITCH', xm + 3, padT + 9);
  }

  ctx.font = '500 8.5px "SF Mono", Menlo, monospace';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (const tick of spec.yTicks) {
    const y = yOf(tick);
    ctx.strokeStyle = 'rgba(148, 186, 255, 0.11)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(padL + plotW, y);
    ctx.stroke();

    ctx.fillStyle = '#738dad';
    ctx.fillText(spec.yFormat ? spec.yFormat(tick) : String(tick), padL - 4, y);
  }

  ctx.textBaseline = 'top';
  for (const tx of [0, 1800, 3600, 5400]) {
    if (tx > tMax) continue;
    const x = xOf(tx);
    ctx.strokeStyle = 'rgba(148, 186, 255, 0.08)';
    ctx.beginPath();
    ctx.moveTo(x, padT);
    ctx.lineTo(x, padT + plotH);
    ctx.stroke();
    ctx.fillStyle = '#627c9e';
    if (tx === 0) {
      ctx.textAlign = 'left';
      ctx.fillText('0s', x, padT + plotH + 3);
    } else if (tx >= tMax) {
      ctx.textAlign = 'right';
      ctx.fillText(`${tx}s`, x + 6, padT + plotH + 3);
    } else {
      ctx.textAlign = 'center';
      ctx.fillText(`${tx}s`, x, padT + plotH + 3);
    }
  }

  if (spec.hRefs) {
    ctx.save();
    ctx.setLineDash([3, 3]);
    for (const ref of spec.hRefs) {
      const y = yOf(ref.val);
      ctx.strokeStyle = ref.color;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();
    }
    ctx.restore();
  }

  const tArr = state.data.t;
  for (const ser of spec.series) {
    ctx.strokeStyle = ser.color;
    ctx.lineWidth = ser.width || 1.65;
    ctx.beginPath();
    for (let i = 0; i < tArr.length; i++) {
      const x = xOf(tArr[i]);
      const y = yOf(ser.get(i));
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  if (spec.series.length > 1) {
    let lx = padL + plotW - 4;
    ctx.font = '600 8.5px "SF Mono", Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'top';
    for (let si = spec.series.length - 1; si >= 0; si--) {
      const ser = spec.series[si];
      if (!ser.label) continue;
      ctx.fillStyle = ser.color;
      ctx.fillText(ser.label, lx, padT + 1);
      lx -= ctx.measureText(ser.label).width + 10;
    }
  }

  const cx = xOf(curT);
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.90)';
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  ctx.moveTo(cx, padT);
  ctx.lineTo(cx, padT + plotH);
  ctx.stroke();

  const { i0, i1, alpha } = getSampleFrame(curT);
  for (const ser of spec.series) {
    const val = lerpNum(ser.get(i0), ser.get(i1), alpha);
    const cy = yOf(val);
    ctx.fillStyle = ser.color;
    ctx.beginPath();
    ctx.arc(cx, cy, 3.2, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#030711';
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  ctx.restore();
}

function renderCharts(curT) {
  const data = state.data;
  if (!data) return;

  if (state.mode === 1) {
    const m1 = data.mode1_mekf;
    const errArr = m1.err_att_deg || m1.err_deg;
    const trueBm = data.meta?.true_bm_uT || [3, 5, 6];

    drawChart(
      dom.chartLeftCanvas,
      {
        log: true,
        yMin: 0.01,
        yMax: 50,
        yTicks: [0.01, 0.1, 1, 10],
        yFormat: (v) => (v < 1 ? String(v) : `${v}°`),
        series: [{ label: 'MEKF', color: '#34d399', width: 1.8, get: (i) => errArr[i] }],
      },
      curT
    );

    drawChart(
      dom.chartRightCanvas,
      {
        log: false,
        yMin: -0.5,
        yMax: 8.8,
        yTicks: [0, 3, 5, 6, 8],
        yFormat: (v) => `${v}`,
        hRefs: [
          { val: trueBm[0], color: 'rgba(248, 113, 113, 0.45)' },
          { val: trueBm[1], color: 'rgba(52, 211, 153, 0.45)' },
          { val: trueBm[2], color: 'rgba(96, 165, 250, 0.45)' },
        ],
        series: [
          { label: 'bx', color: '#f87171', width: 1.5, get: (i) => m1.bm_hat_uT[i][0] },
          { label: 'by', color: '#34d399', width: 1.5, get: (i) => m1.bm_hat_uT[i][1] },
          { label: 'bz', color: '#60a5fa', width: 1.5, get: (i) => m1.bm_hat_uT[i][2] },
        ],
      },
      curT
    );
  } else if (state.mode === 2) {
    const m2 = data.mode2_ctrl;
    const tSw = data.meta?.t_switch_s ?? 2200;

    drawChart(
      dom.chartLeftCanvas,
      {
        log: false,
        yMin: 0,
        yMax: 7.2,
        yTicks: [0, 2, 4, 6],
        yFormat: (v) => `${v}`,
        vMarker: tSw,
        series: [{ label: '‖ω‖', color: '#fb923c', width: 1.8, get: (i) => m2.w_norm_deg_s[i] }],
      },
      curT
    );

    drawChart(
      dom.chartRightCanvas,
      {
        log: true,
        yMin: 0.001,
        yMax: 200,
        yTicks: [0.01, 0.1, 1, 10, 100],
        yFormat: (v) => (v < 1 ? String(v) : `${v}°`),
        vMarker: tSw,
        series: [{ label: 'Nadir', color: '#38bdf8', width: 1.8, get: (i) => m2.nadir_err_deg[i] }],
      },
      curT
    );
  } else {
    const m3 = data.mode3_fdi;
    const fw = data.meta?.fault_windows || [];

    drawChart(
      dom.chartLeftCanvas,
      {
        log: true,
        yMin: 0.02,
        yMax: 80,
        yTicks: [0.1, 1, 10, 50],
        yFormat: (v) => (v < 1 ? v.toFixed(1) : `${v}°`),
        faultWindows: fw,
        series: [
          { label: 'Naive', color: '#f59e0b', width: 1.6, get: (i) => m3.err_naive_deg[i] },
          { label: 'FDI-MEKF', color: '#34d399', width: 1.8, get: (i) => m3.err_ft_deg[i] },
        ],
      },
      curT
    );

    drawChart(
      dom.chartRightCanvas,
      {
        log: true,
        yMin: 0.05,
        yMax: 3000,
        yTicks: [0.1, 1, 10, 100, 1000],
        yFormat: (v) => String(v),
        faultWindows: fw,
        hRefs: [{ val: 16.27, color: 'rgba(248, 113, 113, 0.55)' }],
        series: [{ label: 'NIS χ²', color: '#e879f9', width: 1.65, get: (i) => Math.max(0.1, m3.nis_ft[i]) }],
      },
      curT
    );
  }
}

// ============================================================================
// Unified UI State Management (Engine Switcher, Cockpit, Replay, Layers)
// ============================================================================
function setCockpitOpen(isOpen) {
  state.cockpitOpen = isOpen;
  dom.cockpitDrawer.classList.toggle('collapsed', !isOpen);
  dom.btnToggleCockpit.classList.toggle('active', isOpen);
  dom.btnToggleCockpit.setAttribute('aria-expanded', String(isOpen));
}

function setLayersCollapsed(collapsed) {
  dom.layersPanel.classList.toggle('collapsed', collapsed);
  dom.btnToggleLayers.setAttribute('aria-expanded', String(!collapsed));
  dom.layersChevron.textContent = collapsed ? '▸' : '▾';
}

function syncCockpitFromEngine() {
  if (!state.liveEngine) return;
  const c = state.liveEngine.controls;

  // ADCS Mode buttons
  for (const btn of dom.liveAdcsModes.querySelectorAll('.cmode-btn')) {
    btn.classList.toggle('active', btn.dataset.adcs === c.adcsMode);
  }

  // Target Roll / Pitch / Yaw sliders
  dom.sliderRoll.value = String(Math.round(c.targetEulerDeg[0]));
  dom.sliderPitch.value = String(Math.round(c.targetEulerDeg[1]));
  dom.sliderYaw.value = String(Math.round(c.targetEulerDeg[2]));
  dom.valTargetRoll.textContent = `${Math.round(c.targetEulerDeg[0])}°`;
  dom.valTargetPitch.textContent = `${Math.round(c.targetEulerDeg[1])}°`;
  dom.valTargetYaw.textContent = `${Math.round(c.targetEulerDeg[2])}°`;
  dom.chkRateLimit.checked = Boolean(c.rateLimitEnabled);

  // Fault matrix buttons
  for (const btn of dom.faultMatrix.querySelectorAll('.fbtn')) {
    const ax = btn.dataset.axis;
    const flt = btn.dataset.fault;
    btn.classList.toggle('active', c.faults[ax] === flt);
  }

  // FDI toggle button
  dom.btnFdiToggle.classList.toggle('on', c.fdiEnabled);
  dom.btnFdiToggle.classList.toggle('off', !c.fdiEnabled);
  dom.fdiToggleState.textContent = c.fdiEnabled ? 'ON · PROTECTED' : 'OFF · NAIVE';

  // Star Tracker mode
  for (const btn of dom.stModeToggle.querySelectorAll('.mseg-btn')) {
    btn.classList.toggle('active', btn.dataset.st === c.starTrackerMode);
  }

  // Disturbances & Gains (auto-expand slider range cleanly for 3U/6U scaled gains)
  dom.chkDisturbances.checked = Boolean(c.disturbancesEnabled);
  const kpScaled = +(c.kp * 1e4).toFixed(1);
  const kdScaled = +(c.kd * 1e3).toFixed(1);
  const bdotScaled = +(c.bdotGain * 1e5).toFixed(1);
  dom.sliderKp.max = String(Math.max(8.0, Math.ceil(kpScaled * 1.5)));
  dom.sliderKd.max = String(Math.max(4.0, Math.ceil(kdScaled * 1.5)));
  dom.sliderBdot.max = String(Math.max(6.0, Math.ceil(bdotScaled * 1.5)));
  dom.sliderKp.value = String(kpScaled);
  dom.sliderKd.value = String(kdScaled);
  dom.sliderBdot.value = String(bdotScaled);
  dom.valGainKp.textContent = `${kpScaled.toFixed(1)}e-4`;
  dom.valGainKd.textContent = `${kdScaled.toFixed(1)}e-3`;
  dom.valGainBdot.textContent = `${bdotScaled.toFixed(1)}e-5`;

  // FSW Backend toggle
  for (const btn of dom.fswBackendToggle.querySelectorAll('.sil-btn')) {
    const isC99 = btn.dataset.backend === 'c99';
    btn.classList.toggle('active', isC99 === Boolean(c.useC99Sil));
  }

  // Phase 7: Propulsion Engine & Maneuver Controls Sync
  const pCfg = state.activeScenario?.propulsion || DEFAULT_SCENARIO_FALLBACK.propulsion;
  const chemN = Number(pCfg.chem_thrust_N ?? 0.5);
  const elecMn = Number(pCfg.elec_thrust_N ?? 0.005) * 1000.0;
  if (dom.btnEngChem) {
    dom.btnEngChem.textContent = `🔥 Chem ${chemN >= 1 ? chemN.toFixed(1) : chemN.toFixed(2).replace(/0$/, '')}N`;
  }
  if (dom.btnEngElec) {
    dom.btnEngElec.textContent = `⚡ Ion ${elecMn >= 10 ? elecMn.toFixed(0) : elecMn.toFixed(1).replace(/\.0$/, '')}mN`;
  }
  const pc = state.liveEngine.propControls;
  if (pc) {
    if (dom.propEngineToggle) {
      for (const btn of dom.propEngineToggle.querySelectorAll('.prop-eng-btn')) {
        btn.classList.toggle('active', btn.dataset.propType === pc.engineType);
      }
    }
    if (dom.propManeuverGrid) {
      for (const btn of dom.propManeuverGrid.querySelectorAll('.man-btn')) {
        btn.classList.toggle('active', btn.dataset.maneuver === pc.maneuver);
      }
    }
    if (dom.propManualChips) {
      for (const btn of dom.propManualChips.querySelectorAll('.man-chip')) {
        btn.classList.toggle('active', btn.dataset.maneuver === pc.maneuver);
      }
    }
  }
}

function setLiveRightChart(tab) {
  state.liveRightChart = tab;
  for (const btn of dom.liveRightChartTabs.querySelectorAll('.ctab-btn')) {
    btn.classList.toggle('active', btn.dataset.chart === tab);
  }
  const bm = state.activeScenario?.sensors?.mag_bias_uT || [3, 5, 6];
  const bmStr = `[${bm.map((v) => Number(v).toFixed(0)).join(',')}]`;
  dom.chartRightTitle.textContent =
    tab === 'rate'
      ? 'Body Rate ‖ω‖ [deg/s] & RW Momentum (300 s)'
      : tab === 'orbit'
      ? 'Orbit Altitude, Apogee & Perigee [km] (300 s)'
      : `Online Mag Bias bm̂ vs True ${bmStr} μT (300 s)`;
  if (state.engine === 'live' && state.liveEngine) {
    renderLiveCharts(state.liveEngine.getSnapshot());
  }
}

function setLiveSpeed(spd) {
  state.liveSpeed = spd;
  for (const btn of dom.liveSpeedButtons.querySelectorAll('.spd-btn')) {
    btn.classList.toggle('active', Number(btn.dataset.speed) === spd);
  }
}

function setEngine(engineMode) {
  state.engine = engineMode;
  dom.appShell.dataset.engine = engineMode;

  for (const btn of dom.engineTabs.querySelectorAll('.seg-btn')) {
    const active = btn.dataset.engine === engineMode;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-selected', String(active));
  }

  const isLive = engineMode === 'live';

  // Top bar switching
  if (dom.liveScenarioBar) dom.liveScenarioBar.classList.toggle('hidden', !isLive);
  dom.liveTopBadges.classList.toggle('hidden', !isLive);
  dom.btnToggleCockpit.classList.toggle('hidden', !isLive);
  dom.modeTabs.classList.toggle('hidden', isLive);
  if (!isLive && state.modalOpen) closeScenarioModal();

  // Cockpit drawer visibility (completely hidden in MATLAB Replay)
  dom.cockpitDrawer.classList.toggle('hidden', !isLive);
  if (isLive) {
    setCockpitOpen(state.cockpitOpen);
  }

  // Telemetry strip switching
  dom.teleLive.classList.toggle('hidden', !isLive);
  if (isLive) {
    dom.teleMode1.classList.add('hidden');
    dom.teleMode2.classList.add('hidden');
    dom.teleMode3.classList.add('hidden');
  } else {
    dom.teleMode1.classList.toggle('hidden', state.mode !== 1);
    dom.teleMode2.classList.toggle('hidden', state.mode !== 2);
    dom.teleMode3.classList.toggle('hidden', state.mode !== 3);
  }

  // Transport bar & chart header switching
  dom.liveTransport.classList.toggle('hidden', !isLive);
  dom.replayTransport.classList.toggle('hidden', isLive);
  dom.liveRightChartTabs.classList.toggle('hidden', !isLive);

  // Legend & Chart titles + 3D Scene Adaptation (keep MATLAB Replay 100% regression-free)
  dom.legSt.classList.toggle('hidden', !isLive);
  if (isLive) {
    dom.legRefText.textContent = 'MEKF q̂';
    dom.chartLeftTitle.textContent = 'Pointing Error & MEKF Estimation Error [deg] (Log · 300 s)';
    setLiveRightChart(state.liveRightChart);
    if (state.loaded) {
      morphCubeSatClass(state.liveSatClass || '1U');
      if (state.liveEngine && typeof state.liveEngine.getOrbitGeometrySamples === 'function') {
        rebuildOrbitAndEnv(state.liveEngine.getOrbitGeometrySamples(180));
      }
      state.liveLastEarthTitle = '';
      if (state.liveEngine) {
        const snap = state.liveEngine.getSnapshot();
        updateLiveOsculatingOrbitVisual(snap, true);
        updateLiveScene(snap);
      }
      applyLayerVisibility();
    }
  } else {
    dom.legTarget.classList.add('hidden');
    if (dom.burnBadge) dom.burnBadge.classList.add('hidden');
    if (dom.reentryBanner) dom.reentryBanner.classList.add('hidden');
    if (dom.legApPe) dom.legApPe.classList.add('hidden');
    if (dom.legTargetOrb) dom.legTargetOrb.classList.add('hidden');
    if (state.loaded) {
      morphCubeSatClass('1U');
      applyReplayOrbitAndEnv();
      applyLayerVisibility();
    }
    setMode(state.mode);
  }
}

function setMode(modeNum) {
  state.mode = modeNum;

  for (const btn of dom.modeTabs.querySelectorAll('.seg-btn')) {
    const active = Number(btn.dataset.mode) === modeNum;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-selected', String(active));
  }

  if (state.engine !== 'replay') return;

  dom.teleMode1.classList.toggle('hidden', modeNum !== 1);
  dom.teleMode2.classList.toggle('hidden', modeNum !== 2);
  dom.teleMode3.classList.toggle('hidden', modeNum !== 3);

  dom.legCtrlW.classList.toggle('hidden', modeNum !== 2);
  dom.legCtrlM.classList.toggle('hidden', modeNum !== 2);

  if (modeNum === 1) {
    dom.legRefText.textContent = 'MEKF Cage';
    objs.refCage.material.color.setHex(0x34d399);
    dom.chartLeftTitle.textContent = 'MEKF Attitude Pointing Error [deg] (Log)';
    dom.chartRightTitle.textContent = 'Magnetometer Bias Estimate bm̂ vs True [3,5,6] μT';
  } else if (modeNum === 2) {
    dom.legRefText.textContent = 'Target Nadir';
    objs.refCage.material.color.setHex(0x38bdf8);
    dom.chartLeftTitle.textContent = 'Body Angular Rate ‖ω‖ [deg/s] (B-Dot → RW)';
    dom.chartRightTitle.textContent = 'Nadir Pointing Error [deg] (Log)';
  } else {
    dom.legRefText.textContent = 'FDI / Naive';
    objs.refCage.material.color.setHex(0x34d399);
    dom.chartLeftTitle.textContent = 'Naive vs Fault-Tolerant FDI-MEKF Error [deg]';
    dom.chartRightTitle.textContent = 'FDI Normalized Innovation Squared (NIS χ²)';
  }

  updateSimulationAtTime(state.simTime);
}

function setView(viewMode) {
  state.view = viewMode;
  dom.stage.dataset.view = viewMode;

  for (const btn of dom.viewTabs.querySelectorAll('.seg-btn')) {
    const active = btn.dataset.view === viewMode;
    btn.classList.toggle('active', active);
    btn.setAttribute('aria-selected', String(active));
  }
}

function setPlaying(isPlaying) {
  state.playing = isPlaying;
  dom.btnPlay.classList.toggle('paused', !isPlaying);
  dom.playIcon.textContent = isPlaying ? '❚❚' : '▶';
  dom.playLabel.textContent = isPlaying ? 'PAUSE' : 'PLAY';
}

function setSpeed(spd) {
  state.speed = spd;
  for (const btn of dom.speedButtons.querySelectorAll('.spd-btn')) {
    btn.classList.toggle('active', Number(btn.dataset.speed) === spd);
  }
}

function applyLayerVisibility() {
  if (objs.dipoleGroup) objs.dipoleGroup.visible = state.layers.dipole;
  if (objs.umbraGroup) objs.umbraGroup.visible = state.layers.umbra;
  if (objs.cubeSatOrbit?.fovCone) objs.cubeSatOrbit.fovCone.visible = state.layers.fov;
  if (objs.cubeSatOrbit?.stCone) {
    objs.cubeSatOrbit.stCone.visible = state.engine === 'live' && state.layers.fov;
  }
  if (objs.cubeSatEci?.fovCone) objs.cubeSatEci.fovCone.visible = state.layers.fov;
  if (objs.nadirBeam) objs.nadirBeam.visible = state.layers.fov;
  if (objs.swathRing) objs.swathRing.visible = state.layers.fov;
  if (objs.refCage) objs.refCage.group.visible = state.layers.wireframe;
  if (objs.targetCage && !state.layers.wireframe) objs.targetCage.group.visible = false;
  if (objs.naiveCage && !state.layers.wireframe) objs.naiveCage.group.visible = false;
  if (objs.orbitTriad) objs.orbitTriad.visible = state.layers.vectors;
  if (objs.cubeSatOrbit?.bodyAxesGroup) objs.cubeSatOrbit.bodyAxesGroup.visible = state.layers.vectors;
  if (objs.liveOrbitalGroup) {
    const hasLiveOsc = state.engine === 'live' && state.liveEngine && typeof state.liveEngine.getLiveOsculatingOrbit === 'function';
    objs.liveOrbitalGroup.visible = hasLiveOsc && state.layers.osculating;
    if (objs.orbitRingGroup) {
      objs.orbitRingGroup.visible = !hasLiveOsc;
    }
  }
  if (controlsOrbit) controlsOrbit.autoRotate = state.layers.autoOrbit;
  if (controlsEarth) controlsEarth.autoRotate = state.layers.autoOrbit;
}

function bindChartSeek(canvas) {
  let dragging = false;
  const seekFromEvent = (e) => {
    if (state.engine !== 'replay' || !state.replayReady) return;
    const rect = canvas.getBoundingClientRect();
    const padL = 38;
    const padR = 18;
    const frac = Math.max(
      0,
      Math.min(1, (e.clientX - rect.left - padL) / Math.max(1, rect.width - padL - padR))
    );
    state.simTime = frac * state.duration;
    updateSimulationAtTime(state.simTime);
  };
  canvas.addEventListener('pointerdown', (e) => {
    if (state.engine !== 'replay') return;
    dragging = true;
    canvas.setPointerCapture(e.pointerId);
    seekFromEvent(e);
  });
  canvas.addEventListener('pointermove', (e) => {
    if (dragging) seekFromEvent(e);
  });
  canvas.addEventListener('pointerup', () => {
    dragging = false;
  });
  canvas.addEventListener('pointercancel', () => {
    dragging = false;
  });
}

function triggerLiveReset(preset = 'nadir_acq') {
  if (!state.liveEngine) return;
  if (state.activeScenario && typeof state.liveEngine.applyScenario === 'function' && preset === 'nadir_acq') {
    state.liveEngine.applyScenario(state.activeScenario);
  } else {
    state.liveEngine.reset(preset);
  }
  state.liveTrail = [];
  state.liveLastTrailT = -1;
  state.liveLastEarthTitle = '';
  syncCockpitFromEngine();
  const snap = state.liveEngine.getSnapshot();
  updateLiveOsculatingOrbitVisual(snap, true);
  updateLiveScene(snap);
}

// ============================================================================
// Phase 6: Unified Parametric Scenario Manager & 4-Tab Scenario Builder Modal
// ============================================================================
const DEFAULT_SCENARIO_FALLBACK = {
  schema_version: 1,
  id: 'default_1u_leo_512km',
  name: '1U LEO Nominal (512 km, 83 deg)',
  description: 'Nominal 1U CubeSat 512 km polar LEO baseline',
  orbit: {
    alt_km: 512.0,
    inc_deg: 83.0,
    raan_deg: 25.0,
    gmst0_deg: 15.0,
    eps_deg: 11.7,
    sun_eci: [0.780303, 0.350136, 0.518201],
    igrf_year: 2024.5,
    dt_s: 0.1,
    duration_s: 5400.0,
    rho_atm_override: null,
  },
  spacecraft: {
    class: '1U',
    J_diag_kgm2: [0.0021, 0.002, 0.0019],
    J_offdiag_kgm2: [0.0, 0.0, 0.0],
    sat_area_m2: 0.01,
    r_cp_m: [0.008, -0.006, 0.005],
    C_D: 2.2,
    q_refl: 0.35,
    m_residual_Am2: [0.0001, -0.00008, 0.00005],
    NT_const_Nm: 3.6e-10,
    disturbances_enabled: true,
  },
  initial: {
    n_seed: 6,
    open_loop_euler_deg: [-1.2605, 1.2605, 0.974],
    open_loop_w_deg_s: [0.04584, 0.05157, 0.0573],
    ctrl_euler_deg: [45.0, -35.0, 60.0],
    ctrl_w_deg_s: [4.5837, -3.4377, 2.8648],
    live_euler_deg: [35.0, -25.0, 45.0],
    live_w_deg_s: [2.0, -1.5, 1.0],
    live_mode: 'nadir',
    h_rw_init_mNms: [0.0, 0.0, 0.0],
  },
  sensors: {
    rng_seed: 42,
    mag_bias_uT: [3.0, 5.0, 6.0],
    mag_sigma_uT: 1.66,
    mag_bias_dc: [0.04, 0.06, 0.08],
    mag_sigma_dc: 0.008,
    sun_sigma_deg: 0.5,
    gyro_bias_deg_s: [0.1146, -0.0859, 0.0573],
    gyro_sigma_arw_rad_s: 0.0002,
    gyro_sigma_rrw: 1.0e-6,
    st_boresight_b: [0.0, 0.0, -1.0],
    st_sigma_xy_arcsec: 10.0,
    st_sigma_z_arcsec: 50.0,
    st_rate_hz: 2.0,
    st_sun_koz_deg: 30.0,
    st_earth_koz_deg: 25.0,
    st_rate_max_deg_s: 1.5,
  },
  faults: {
    enabled: true,
    schedule: [
      { axis: 1, type: 'bias', t_start: 1200.0, t_end: 1600.0, magnitude: 25.0 },
      { axis: 2, type: 'stuck', t_start: 2400.0, t_end: 2800.0, magnitude: 0.0 },
      { axis: 3, type: 'noise', t_start: 4200.0, t_end: 4600.0, magnitude: 25.0 },
    ],
  },
  actuators: {
    mtq_m_max_Am2: 0.2,
    rw_T_max_mNm: 1.0,
    rw_h_max_mNms: 15.0,
  },
  control_estimation: {
    t_switch_s: 2200.0,
    bdot_gain: 2.0e-5,
    pd_kp: 2.2e-4,
    pd_kd: 1.2e-3,
    dump_gain: 1.5e-3,
    slew_w_max_deg_s: 2.5,
    rate_limit_enabled: true,
    mekf_init_err_deg: [15.0, -10.0, 20.0],
    fdi_enabled: true,
    fdi_axis_z_thresh: 3.5,
    fdi_r_inflate: 1.0e6,
  },
  propulsion: {
    type: 'chemical',
    m_dry_kg: 1.0,
    m_prop_kg: 0.35,
    chem_thrust_N: 0.5,
    chem_isp_s: 220.0,
    elec_thrust_N: 0.005,
    elec_isp_s: 1500.0,
    nozzle_dir_b: [-1.0, 0.0, 0.0],
    r_thr_offset_m: [0.0, 0.0015, -0.001],
    burn_align_tol_deg: 2.0,
    j2_j3_j4_enabled: true,
    reentry_alt_km: 120.0,
  },
};

const TYPICAL_CLASS_SPECS = {
  '1U': {
    J_diag_kgm2: [0.0021, 0.002, 0.0019],
    J_offdiag_kgm2: [0.0, 0.0, 0.0],
    sat_area_m2: 0.01,
    r_cp_m: [0.008, -0.006, 0.005],
    m_residual_Am2: [0.0001, -0.00008, 0.00005],
    mtq_m_max_Am2: 0.2,
    rw_T_max_mNm: 1.0,
    rw_h_max_mNms: 15.0,
    bdot_gain: 2.0e-5,
    pd_kp: 2.2e-4,
    pd_kd: 1.2e-3,
    dump_gain: 1.5e-3,
    propulsion: {
      m_dry_kg: 1.0,
      m_prop_kg: 0.35,
      chem_thrust_N: 0.5,
      chem_isp_s: 220.0,
      elec_thrust_N: 0.005,
      elec_isp_s: 1500.0,
      r_thr_offset_m: [0.0, 0.0015, -0.001],
    },
  },
  '3U': {
    J_diag_kgm2: [0.025, 0.025, 0.0065],
    J_offdiag_kgm2: [0.0, 0.0, 0.0],
    sat_area_m2: 0.03,
    r_cp_m: [0.015, -0.012, 0.01],
    m_residual_Am2: [0.00025, -0.0002, 0.00015],
    mtq_m_max_Am2: 0.4,
    rw_T_max_mNm: 3.0,
    rw_h_max_mNms: 40.0,
    bdot_gain: 8.0e-5,
    pd_kp: 1.6e-3,
    pd_kd: 8.5e-3,
    dump_gain: 2.0e-3,
    propulsion: {
      m_dry_kg: 3.2,
      m_prop_kg: 0.8,
      chem_thrust_N: 1.2,
      chem_isp_s: 225.0,
      elec_thrust_N: 0.012,
      elec_isp_s: 1600.0,
      r_thr_offset_m: [0.0, 0.002, -0.0015],
    },
  },
  '6U': {
    J_diag_kgm2: [0.055, 0.075, 0.032],
    J_offdiag_kgm2: [0.0, 0.0, 0.0],
    sat_area_m2: 0.06,
    r_cp_m: [0.022, -0.016, 0.014],
    m_residual_Am2: [0.00045, -0.00035, 0.00025],
    mtq_m_max_Am2: 0.8,
    rw_T_max_mNm: 6.0,
    rw_h_max_mNms: 80.0,
    bdot_gain: 1.8e-4,
    pd_kp: 3.5e-3,
    pd_kd: 1.8e-2,
    dump_gain: 3.0e-3,
    propulsion: {
      m_dry_kg: 6.5,
      m_prop_kg: 1.8,
      chem_thrust_N: 2.5,
      chem_isp_s: 230.0,
      elec_thrust_N: 0.025,
      elec_isp_s: 1800.0,
      r_thr_offset_m: [0.0, 0.0025, -0.002],
    },
  },
};

function deepClone(obj) {
  return JSON.parse(JSON.stringify(obj));
}

function showToast(message, kind = 'success', durationMs = 4200) {
  if (!dom.toastContainer) return;
  const el = document.createElement('div');
  el.className = `toast ${kind}`;
  el.textContent = message;
  dom.toastContainer.appendChild(el);
  setTimeout(() => {
    el.classList.add('fade-out');
    setTimeout(() => el.remove(), 260);
  }, durationMs);
}

function formatScenarioDropdownLabel(item) {
  if (!item) return '';
  const id = item.id || '';
  if (id === 'default_1u_leo_512km') return '1U LEO 512km';
  if (id === '3u_sso_earth_obs') return '3U SSO 600km';
  if (id === 'iss_400km_high_drag') return 'ISS 408km Drag';
  if (id === 'fault_storm_stress') return 'Fault Storm';
  return item.name || id;
}

function computeFallbackOrbitGeom(scen, numPts = 180) {
  const orb = scen?.orbit || DEFAULT_SCENARIO_FALLBACK.orbit;
  const R_E_km = 6378.14;
  const alt_km = Number(orb.alt_km) || 512.0;
  const r0_km = R_E_km + alt_km;
  const inc = THREE.MathUtils.degToRad(Number(orb.inc_deg) || 83.0);
  const raan = THREE.MathUtils.degToRad(Number(orb.raan_deg) || 25.0);
  const cR = Math.cos(raan);
  const sR = Math.sin(raan);
  const cI = Math.cos(inc);
  const sI = Math.sin(inc);
  const sRaw = orb.sun_eci || [0.780303, 0.350136, 0.518201];
  const sNorm = Math.hypot(sRaw[0], sRaw[1], sRaw[2]) || 1;
  const sun = [sRaw[0] / sNorm, sRaw[1] / sNorm, sRaw[2] / sNorm];

  const r_eci_units = [];
  const in_eclipse = [];
  for (let i = 0; i < numPts; i++) {
    const u = (i / numPts) * Math.PI * 2;
    const cu = Math.cos(u);
    const su = Math.sin(u);
    const rx = r0_km * (cR * cu - sR * su * cI);
    const ry = r0_km * (sR * cu + cR * su * cI);
    const rz = r0_km * (su * sI);
    r_eci_units.push([rx * KM_TO_SCENE, ry * KM_TO_SCENE, rz * KM_TO_SCENE]);
    const proj = rx * sun[0] + ry * sun[1] + rz * sun[2];
    const px = rx - proj * sun[0];
    const py = ry - proj * sun[1];
    const pz = rz - proj * sun[2];
    const perp = Math.hypot(px, py, pz);
    in_eclipse.push(proj < 0 && perp < R_E_km ? 1 : 0);
  }
  return {
    r_eci_units,
    in_eclipse,
    sun_eci: sun,
    R_E_units: R_E_km * KM_TO_SCENE,
    r0_units: r0_km * KM_TO_SCENE,
    eps_rad: THREE.MathUtils.degToRad(Number(orb.eps_deg) || 11.7),
    alt_km,
    inc_deg: Number(orb.inc_deg) || 83.0,
    raan_deg: Number(orb.raan_deg) || 25.0,
  };
}

function populateScenarioDropdowns(scenarios, selectedId) {
  state.scenariosList = scenarios || [];
  const selects = [dom.selScenario, dom.sbPresetLoad].filter(Boolean);
  for (const sel of selects) {
    sel.innerHTML = '';
    for (const s of state.scenariosList) {
      const opt = document.createElement('option');
      opt.value = s.id;
      opt.textContent = sel === dom.selScenario ? formatScenarioDropdownLabel(s) : `${s.name || s.id} (${s.id})`;
      if (s.description) opt.title = s.description;
      sel.appendChild(opt);
    }
    if (selectedId && [...sel.options].some((o) => o.value === selectedId)) {
      sel.value = selectedId;
    }
  }
}

async function fetchScenariosList(selectIdAfter = null) {
  try {
    const resp = await fetch('/api/scenarios');
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const payload = await resp.json();
    if (payload && payload.ok && Array.isArray(payload.scenarios) && payload.scenarios.length > 0) {
      populateScenarioDropdowns(payload.scenarios, selectIdAfter || state.activeScenarioId);
      return payload.scenarios;
    }
  } catch (err) {
    // Graceful offline fallback
    populateScenarioDropdowns(
      [
        {
          id: DEFAULT_SCENARIO_FALLBACK.id,
          name: DEFAULT_SCENARIO_FALLBACK.name,
          description: DEFAULT_SCENARIO_FALLBACK.description,
          class: '1U',
          alt_km: 512.0,
          inc_deg: 83.0,
        },
      ],
      state.activeScenarioId
    );
  }
  return state.scenariosList;
}

function applyScenarioToLive(scen, { silent = false } = {}) {
  if (!scen || !state.liveEngine) return;
  const cloned = deepClone(scen);
  state.activeScenario = cloned;
  state.activeScenarioId = cloned.id || 'custom_scenario';

  // 1) Apply to LiveCubeSatEngine (JS + ANSI C99 SIL dynamic config)
  if (typeof state.liveEngine.applyScenario === 'function') {
    state.liveEngine.applyScenario(cloned);
  }

  // 2) Keep top-bar dropdown in sync (add temporary option if unsaved custom ID)
  if (dom.selScenario) {
    const hasOpt = [...dom.selScenario.options].some((o) => o.value === state.activeScenarioId);
    if (!hasOpt) {
      const opt = document.createElement('option');
      opt.value = state.activeScenarioId;
      opt.textContent = cloned.name || state.activeScenarioId;
      dom.selScenario.appendChild(opt);
    }
    dom.selScenario.value = state.activeScenarioId;
  }

  // 3) Morph 3D CubeSat Class (1U | 3U | 6U) & Reference Wireframes
  const satCls = normalizeSatClass(cloned.spacecraft?.class || '1U');
  state.liveSatClass = satCls;
  if (state.engine === 'live') {
    morphCubeSatClass(satCls);
  }

  // 4) Rebuild 3D LEO Orbit Ring, Sun Light/Flare, Umbra Cylinder, Dipole Tilt & HUD Titles
  const geom =
    typeof state.liveEngine.getOrbitGeometrySamples === 'function'
      ? state.liveEngine.getOrbitGeometrySamples(180)
      : computeFallbackOrbitGeom(cloned, 180);
  if (state.engine === 'live' && state.loaded) {
    rebuildOrbitAndEnv(geom);
  }

  // 5) Clear Boresight Trail, Sync Cockpit Sliders & Refresh Live HUD / Charts
  state.liveTrail = [];
  state.liveLastTrailT = -1;
  state.liveLastEarthTitle = '';
  syncCockpitFromEngine();
  setLiveRightChart(state.liveRightChart);

  if (state.engine === 'live' && state.loaded) {
    const snap = state.liveEngine.getSnapshot();
    if (snap) {
      updateLiveOsculatingOrbitVisual(snap, true);
      updateLiveScene(snap);
    }
    applyLayerVisibility();
  }

  if (!silent) {
    const alt = Number(cloned.orbit?.alt_km ?? 512).toFixed(0);
    const inc = Number(cloned.orbit?.inc_deg ?? 83).toFixed(1);
    showToast(`Applied ${cloned.name || state.activeScenarioId} (${satCls} · ${alt} km · ${inc}°)`, 'info', 3000);
  }
}

async function loadAndApplyScenarioById(id) {
  if (!id) return;
  try {
    const resp = await fetch(`/api/scenarios/${encodeURIComponent(id)}`);
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const scen = await resp.json();
    applyScenarioToLive(scen);
  } catch (err) {
    showToast(`Failed to load scenario "${id}": ${err.message}`, 'error');
  }
}

// ----------------------------------------------------------------------------
// 4-Tab Scenario Builder Modal Helpers
// ----------------------------------------------------------------------------
function setModalTab(tabName) {
  state.modalTab = tabName;
  if (dom.sbTabs) {
    for (const btn of dom.sbTabs.querySelectorAll('.sb-tab')) {
      const active = btn.dataset.tab === tabName;
      btn.classList.toggle('active', active);
      btn.setAttribute('aria-selected', String(active));
    }
  }
  for (const panel of dom.sbPanels) {
    if (!panel) continue;
    panel.classList.toggle('hidden', panel.dataset.tab !== tabName);
  }
}

function setModalSatClass(cls) {
  const norm = normalizeSatClass(cls);
  state.modalSatClass = norm;
  if (dom.sbClassBtns) {
    for (const btn of dom.sbClassBtns.querySelectorAll('.seg-btn')) {
      btn.classList.toggle('active', btn.dataset.class === norm);
    }
  }
  if (dom.btnSbFillClass) {
    dom.btnSbFillClass.textContent = `⚡ Fill Typical ${norm} Inertia / Area`;
  }
}

function updateDerivedPreview() {
  const R_E_km = 6378.14;
  const MU = 3.98601e14;
  const altKm = Number(dom.sbAltKm.value);
  const altValid = Number.isFinite(altKm) && altKm > 50;
  const aKm = altValid ? altKm : 512.0;
  const r0Km = R_E_km + aKm;
  const r0M = r0Km * 1000.0;
  const w0 = Math.sqrt(MU / (r0M * r0M * r0M));
  const tOrbMin = (2 * Math.PI) / w0 / 60.0;

  const rhoStr = dom.sbRhoOverride.value.trim();
  const rhoOverride = rhoStr === '' ? NaN : Number(rhoStr);
  const rho =
    Number.isFinite(rhoOverride) && rhoOverride > 0
      ? rhoOverride
      : 5.0e-13 * Math.exp(-(aKm - 512.0) / 60.0);

  const earthKozMargin = Number(dom.sbStEarthKoz.value);
  const marginDeg = Number.isFinite(earthKozMargin) ? earthKozMargin : 25.0;
  const halfConeDeg = Math.asin(Math.min(1, R_E_km / r0Km)) * RAD2DEG;
  const totalExclDeg = halfConeDeg + marginDeg;

  dom.sbDerR0.textContent = `${r0Km.toFixed(1)} km`;
  dom.sbDerW0.textContent = `${w0.toExponential(4)} rad/s`;
  dom.sbDerTorb.textContent = `${tOrbMin.toFixed(2)} min`;
  dom.sbDerRho.textContent = `${rho.toExponential(2)} kg/m³`;
  dom.sbDerEkoz.textContent = `${totalExclDeg.toFixed(1)}° (${halfConeDeg.toFixed(1)}°+${marginDeg.toFixed(0)}°)`;
}

function populateModalFromScenario(scen) {
  const base = deepClone(DEFAULT_SCENARIO_FALLBACK);
  const s = deepClone(scen || base);
  // Merge top-level groups defensively so missing keys fall back cleanly
  for (const grp of ['orbit', 'spacecraft', 'initial', 'sensors', 'faults', 'actuators', 'control_estimation', 'propulsion']) {
    s[grp] = Object.assign({}, base[grp], s[grp] || {});
  }
  state.modalBaseScenario = s;

  // Header Identity
  dom.sbName.value = s.name || '';
  dom.sbId.value = s.id || '';
  dom.sbDesc.value = s.description || '';
  if (dom.sbPresetLoad && [...dom.sbPresetLoad.options].some((o) => o.value === s.id)) {
    dom.sbPresetLoad.value = s.id;
  }

  // Tab 1: Orbit & Environment
  const o = s.orbit;
  dom.sbAltKm.value = String(o.alt_km);
  dom.sbIncDeg.value = String(o.inc_deg);
  dom.sbRaanDeg.value = String(o.raan_deg);
  dom.sbGmst0Deg.value = String(o.gmst0_deg);
  dom.sbEpsDeg.value = String(o.eps_deg);
  dom.sbRhoOverride.value = o.rho_atm_override != null && o.rho_atm_override > 0 ? String(o.rho_atm_override) : '';
  const sun = o.sun_eci || [0.780303, 0.350136, 0.518201];
  dom.sbSunX.value = String(sun[0]);
  dom.sbSunY.value = String(sun[1]);
  dom.sbSunZ.value = String(sun[2]);
  dom.sbDurationS.value = String(o.duration_s);
  dom.sbDtS.value = String(o.dt_s);

  // Tab 2: Spacecraft & Initial State
  const sc = s.spacecraft;
  setModalSatClass(sc.class || '1U');
  dom.sbJx.value = String(sc.J_diag_kgm2[0]);
  dom.sbJy.value = String(sc.J_diag_kgm2[1]);
  dom.sbJz.value = String(sc.J_diag_kgm2[2]);
  const jOff = sc.J_offdiag_kgm2 || [0, 0, 0];
  dom.sbJxy.value = String(jOff[0]);
  dom.sbJxz.value = String(jOff[1]);
  dom.sbJyz.value = String(jOff[2]);
  dom.sbArea.value = String(sc.sat_area_m2);
  dom.sbCd.value = String(sc.C_D);
  dom.sbQrefl.value = String(sc.q_refl);
  dom.sbRcpX.value = String(sc.r_cp_m[0]);
  dom.sbRcpY.value = String(sc.r_cp_m[1]);
  dom.sbRcpZ.value = String(sc.r_cp_m[2]);
  dom.sbMresX.value = String(sc.m_residual_Am2[0]);
  dom.sbMresY.value = String(sc.m_residual_Am2[1]);
  dom.sbMresZ.value = String(sc.m_residual_Am2[2]);
  dom.sbDistEn.checked = Boolean(sc.disturbances_enabled);

  const ini = s.initial;
  dom.sbInitRoll.value = String(ini.live_euler_deg[0]);
  dom.sbInitPitch.value = String(ini.live_euler_deg[1]);
  dom.sbInitYaw.value = String(ini.live_euler_deg[2]);
  dom.sbInitWx.value = String(ini.live_w_deg_s[0]);
  dom.sbInitWy.value = String(ini.live_w_deg_s[1]);
  dom.sbInitWz.value = String(ini.live_w_deg_s[2]);
  dom.sbInitMode.value = ini.live_mode || 'nadir';
  const hrw = ini.h_rw_init_mNms || [0, 0, 0];
  dom.sbHrwX.value = String(hrw[0]);
  dom.sbHrwY.value = String(hrw[1]);
  dom.sbHrwZ.value = String(hrw[2]);

  // Tab 3: Sensors & Faults
  const sn = s.sensors;
  dom.sbMagBx.value = String(sn.mag_bias_uT[0]);
  dom.sbMagBy.value = String(sn.mag_bias_uT[1]);
  dom.sbMagBz.value = String(sn.mag_bias_uT[2]);
  dom.sbMagSig.value = String(sn.mag_sigma_uT);
  dom.sbSunSig.value = String(sn.sun_sigma_deg);
  dom.sbGyroBx.value = String(sn.gyro_bias_deg_s[0]);
  dom.sbGyroBy.value = String(sn.gyro_bias_deg_s[1]);
  dom.sbGyroBz.value = String(sn.gyro_bias_deg_s[2]);
  dom.sbGyroArw.value = String(sn.gyro_sigma_arw_rad_s);
  dom.sbStSigXy.value = String(sn.st_sigma_xy_arcsec);
  dom.sbStSigZ.value = String(sn.st_sigma_z_arcsec);
  dom.sbStRate.value = String(sn.st_rate_hz);
  dom.sbStRateMax.value = String(sn.st_rate_max_deg_s);
  dom.sbStSunKoz.value = String(sn.st_sun_koz_deg);
  dom.sbStEarthKoz.value = String(sn.st_earth_koz_deg);

  const fl = s.faults || { enabled: true, schedule: [] };
  dom.sbFaultsEn.checked = Boolean(fl.enabled);
  const sched = Array.isArray(fl.schedule) ? fl.schedule : [];
  for (let i = 0; i < 3; i++) {
    const row = dom.sbFaultRows[i];
    const entry = sched[i] || { axis: i + 1, type: 'none', t_start: 0, t_end: 0, magnitude: 0 };
    row.axis.value = String(entry.axis ?? i + 1);
    row.type.value = entry.type || 'none';
    row.tStart.value = String(entry.t_start ?? 0);
    row.tEnd.value = String(entry.t_end ?? 0);
    row.mag.value = String(entry.magnitude ?? 0);
  }

  // Tab 4: Actuators & Control
  const act = s.actuators;
  dom.sbMtqMax.value = String(act.mtq_m_max_Am2);
  dom.sbRwTmax.value = String(act.rw_T_max_mNm);
  dom.sbRwHmax.value = String(act.rw_h_max_mNms);

  const ce = s.control_estimation;
  dom.sbTswitch.value = String(ce.t_switch_s);
  dom.sbBdot.value = String(ce.bdot_gain);
  dom.sbKp.value = String(ce.pd_kp);
  dom.sbKd.value = String(ce.pd_kd);
  dom.sbDump.value = String(ce.dump_gain);
  dom.sbSlewMax.value = String(ce.slew_w_max_deg_s);
  dom.sbRateLim.checked = Boolean(ce.rate_limit_enabled);
  dom.sbFdiEn.checked = Boolean(ce.fdi_enabled);
  dom.sbFdiZ.value = String(ce.fdi_axis_z_thresh);
  dom.sbFdiR.value = String(ce.fdi_r_inflate);

  // Tab 4 Propulsion System sub-section (Phase 7)
  const pr = s.propulsion || base.propulsion;
  if (dom.sbPropType) dom.sbPropType.value = pr.type === 'electric' ? 'electric' : 'chemical';
  if (dom.sbPropMdry) dom.sbPropMdry.value = String(pr.m_dry_kg ?? 1.0);
  if (dom.sbPropMprop) dom.sbPropMprop.value = String(pr.m_prop_kg ?? 0.35);
  if (dom.sbPropCthrust) dom.sbPropCthrust.value = String(pr.chem_thrust_N ?? 0.5);
  if (dom.sbPropCisp) dom.sbPropCisp.value = String(pr.chem_isp_s ?? 220.0);
  if (dom.sbPropEthrust) dom.sbPropEthrust.value = String(pr.elec_thrust_N ?? 0.005);
  if (dom.sbPropEisp) dom.sbPropEisp.value = String(pr.elec_isp_s ?? 1500.0);
  const thrOff = Array.isArray(pr.r_thr_offset_m) ? pr.r_thr_offset_m : [0.0, 0.0015, -0.001];
  if (dom.sbPropOffx) dom.sbPropOffx.value = String(thrOff[0] ?? 0.0);
  if (dom.sbPropOffy) dom.sbPropOffy.value = String(thrOff[1] ?? 0.0015);
  if (dom.sbPropOffz) dom.sbPropOffz.value = String(thrOff[2] ?? -0.001);
  if (dom.sbPropJ234) dom.sbPropJ234.checked = pr.j2_j3_j4_enabled !== false;

  dom.sbStatusMsg.textContent = '';
  dom.sbStatusMsg.className = 'sb-status-msg mono';
  updateDerivedPreview();
}

const populateBuilderForm = populateModalFromScenario;

function fillTypicalClassSpecs(cls) {
  const spec = TYPICAL_CLASS_SPECS[normalizeSatClass(cls)];
  if (!spec) return;
  dom.sbJx.value = String(spec.J_diag_kgm2[0]);
  dom.sbJy.value = String(spec.J_diag_kgm2[1]);
  dom.sbJz.value = String(spec.J_diag_kgm2[2]);
  dom.sbJxy.value = String(spec.J_offdiag_kgm2[0]);
  dom.sbJxz.value = String(spec.J_offdiag_kgm2[1]);
  dom.sbJyz.value = String(spec.J_offdiag_kgm2[2]);
  dom.sbArea.value = String(spec.sat_area_m2);
  dom.sbRcpX.value = String(spec.r_cp_m[0]);
  dom.sbRcpY.value = String(spec.r_cp_m[1]);
  dom.sbRcpZ.value = String(spec.r_cp_m[2]);
  dom.sbMresX.value = String(spec.m_residual_Am2[0]);
  dom.sbMresY.value = String(spec.m_residual_Am2[1]);
  dom.sbMresZ.value = String(spec.m_residual_Am2[2]);
  dom.sbMtqMax.value = String(spec.mtq_m_max_Am2);
  dom.sbRwTmax.value = String(spec.rw_T_max_mNm);
  dom.sbRwHmax.value = String(spec.rw_h_max_mNms);
  dom.sbBdot.value = String(spec.bdot_gain);
  dom.sbKp.value = String(spec.pd_kp);
  dom.sbKd.value = String(spec.pd_kd);
  dom.sbDump.value = String(spec.dump_gain);
  if (spec.propulsion) {
    const p = spec.propulsion;
    if (dom.sbPropMdry) dom.sbPropMdry.value = String(p.m_dry_kg);
    if (dom.sbPropMprop) dom.sbPropMprop.value = String(p.m_prop_kg);
    if (dom.sbPropCthrust) dom.sbPropCthrust.value = String(p.chem_thrust_N);
    if (dom.sbPropCisp) dom.sbPropCisp.value = String(p.chem_isp_s);
    if (dom.sbPropEthrust) dom.sbPropEthrust.value = String(p.elec_thrust_N);
    if (dom.sbPropEisp) dom.sbPropEisp.value = String(p.elec_isp_s);
    if (dom.sbPropOffx) dom.sbPropOffx.value = String(p.r_thr_offset_m[0]);
    if (dom.sbPropOffy) dom.sbPropOffy.value = String(p.r_thr_offset_m[1]);
    if (dom.sbPropOffz) dom.sbPropOffz.value = String(p.r_thr_offset_m[2]);
  }

  dom.sbStatusMsg.textContent = `Filled typical ${cls} inertia, area, actuators, propulsion & gains`;
  dom.sbStatusMsg.className = 'sb-status-msg mono ok';
}

function readNum(el, label) {
  const v = Number(el.value);
  if (!Number.isFinite(v)) {
    throw new Error(`Invalid number for ${label}`);
  }
  return v;
}

function collectScenarioFromModal() {
  const id = dom.sbId.value.trim();
  if (!/^[a-zA-Z0-9_-]{1,64}$/.test(id)) {
    throw new Error('Scenario ID must match [a-zA-Z0-9_-]{1,64}');
  }
  const name = dom.sbName.value.trim() || id;
  const description = dom.sbDesc.value.trim();

  const out = deepClone(state.modalBaseScenario || DEFAULT_SCENARIO_FALLBACK);
  out.schema_version = 1;
  out.id = id;
  out.name = name;
  out.description = description;

  // Normalize Sun ECI
  const sx = readNum(dom.sbSunX, 'sun_eci.x');
  const sy = readNum(dom.sbSunY, 'sun_eci.y');
  const sz = readNum(dom.sbSunZ, 'sun_eci.z');
  const sNorm = Math.hypot(sx, sy, sz);
  if (sNorm < 1e-6) throw new Error('sun_eci vector cannot be zero');

  const rhoTxt = dom.sbRhoOverride.value.trim();
  let rhoOverride = null;
  if (rhoTxt !== '') {
    const rv = Number(rhoTxt);
    if (!Number.isFinite(rv) || rv <= 0) throw new Error('rho_atm_override must be > 0 or blank');
    rhoOverride = rv;
  }

  out.orbit = {
    ...out.orbit,
    alt_km: readNum(dom.sbAltKm, 'alt_km'),
    inc_deg: readNum(dom.sbIncDeg, 'inc_deg'),
    raan_deg: readNum(dom.sbRaanDeg, 'raan_deg'),
    gmst0_deg: readNum(dom.sbGmst0Deg, 'gmst0_deg'),
    eps_deg: readNum(dom.sbEpsDeg, 'eps_deg'),
    sun_eci: [+(sx / sNorm).toFixed(6), +(sy / sNorm).toFixed(6), +(sz / sNorm).toFixed(6)],
    dt_s: readNum(dom.sbDtS, 'dt_s'),
    duration_s: readNum(dom.sbDurationS, 'duration_s'),
    rho_atm_override: rhoOverride,
  };

  const jx = readNum(dom.sbJx, 'Jx');
  const jy = readNum(dom.sbJy, 'Jy');
  const jz = readNum(dom.sbJz, 'Jz');
  if (jx <= 0 || jy <= 0 || jz <= 0) throw new Error('J_diag entries must be positive');

  out.spacecraft = {
    ...out.spacecraft,
    class: state.modalSatClass,
    J_diag_kgm2: [jx, jy, jz],
    J_offdiag_kgm2: [
      readNum(dom.sbJxy, 'Jxy'),
      readNum(dom.sbJxz, 'Jxz'),
      readNum(dom.sbJyz, 'Jyz'),
    ],
    sat_area_m2: readNum(dom.sbArea, 'sat_area_m2'),
    r_cp_m: [
      readNum(dom.sbRcpX, 'r_cp.x'),
      readNum(dom.sbRcpY, 'r_cp.y'),
      readNum(dom.sbRcpZ, 'r_cp.z'),
    ],
    C_D: readNum(dom.sbCd, 'C_D'),
    q_refl: readNum(dom.sbQrefl, 'q_refl'),
    m_residual_Am2: [
      readNum(dom.sbMresX, 'm_residual.x'),
      readNum(dom.sbMresY, 'm_residual.y'),
      readNum(dom.sbMresZ, 'm_residual.z'),
    ],
    disturbances_enabled: dom.sbDistEn.checked,
  };

  out.initial = {
    ...out.initial,
    live_euler_deg: [
      readNum(dom.sbInitRoll, 'live_euler_deg[0]'),
      readNum(dom.sbInitPitch, 'live_euler_deg[1]'),
      readNum(dom.sbInitYaw, 'live_euler_deg[2]'),
    ],
    live_w_deg_s: [
      readNum(dom.sbInitWx, 'live_w_deg_s[0]'),
      readNum(dom.sbInitWy, 'live_w_deg_s[1]'),
      readNum(dom.sbInitWz, 'live_w_deg_s[2]'),
    ],
    live_mode: dom.sbInitMode.value,
    h_rw_init_mNms: [
      readNum(dom.sbHrwX, 'h_rw_init[0]'),
      readNum(dom.sbHrwY, 'h_rw_init[1]'),
      readNum(dom.sbHrwZ, 'h_rw_init[2]'),
    ],
  };

  out.sensors = {
    ...out.sensors,
    mag_bias_uT: [
      readNum(dom.sbMagBx, 'mag_bias_uT[0]'),
      readNum(dom.sbMagBy, 'mag_bias_uT[1]'),
      readNum(dom.sbMagBz, 'mag_bias_uT[2]'),
    ],
    mag_sigma_uT: readNum(dom.sbMagSig, 'mag_sigma_uT'),
    sun_sigma_deg: readNum(dom.sbSunSig, 'sun_sigma_deg'),
    gyro_bias_deg_s: [
      readNum(dom.sbGyroBx, 'gyro_bias_deg_s[0]'),
      readNum(dom.sbGyroBy, 'gyro_bias_deg_s[1]'),
      readNum(dom.sbGyroBz, 'gyro_bias_deg_s[2]'),
    ],
    gyro_sigma_arw_rad_s: readNum(dom.sbGyroArw, 'gyro_sigma_arw_rad_s'),
    st_sigma_xy_arcsec: readNum(dom.sbStSigXy, 'st_sigma_xy_arcsec'),
    st_sigma_z_arcsec: readNum(dom.sbStSigZ, 'st_sigma_z_arcsec'),
    st_rate_hz: readNum(dom.sbStRate, 'st_rate_hz'),
    st_rate_max_deg_s: readNum(dom.sbStRateMax, 'st_rate_max_deg_s'),
    st_sun_koz_deg: readNum(dom.sbStSunKoz, 'st_sun_koz_deg'),
    st_earth_koz_deg: readNum(dom.sbStEarthKoz, 'st_earth_koz_deg'),
  };

  out.faults = {
    enabled: dom.sbFaultsEn.checked,
    schedule: dom.sbFaultRows.map((row, idx) => ({
      axis: Number(row.axis.value) || idx + 1,
      type: row.type.value || 'none',
      t_start: readNum(row.tStart, `F${idx + 1}.t_start`),
      t_end: readNum(row.tEnd, `F${idx + 1}.t_end`),
      magnitude: readNum(row.mag, `F${idx + 1}.magnitude`),
    })),
  };

  out.actuators = {
    mtq_m_max_Am2: readNum(dom.sbMtqMax, 'mtq_m_max_Am2'),
    rw_T_max_mNm: readNum(dom.sbRwTmax, 'rw_T_max_mNm'),
    rw_h_max_mNms: readNum(dom.sbRwHmax, 'rw_h_max_mNms'),
  };

  out.control_estimation = {
    ...out.control_estimation,
    t_switch_s: readNum(dom.sbTswitch, 't_switch_s'),
    bdot_gain: readNum(dom.sbBdot, 'bdot_gain'),
    pd_kp: readNum(dom.sbKp, 'pd_kp'),
    pd_kd: readNum(dom.sbKd, 'pd_kd'),
    dump_gain: readNum(dom.sbDump, 'dump_gain'),
    slew_w_max_deg_s: readNum(dom.sbSlewMax, 'slew_w_max_deg_s'),
    rate_limit_enabled: dom.sbRateLim.checked,
    fdi_enabled: dom.sbFdiEn.checked,
    fdi_axis_z_thresh: readNum(dom.sbFdiZ, 'fdi_axis_z_thresh'),
    fdi_r_inflate: readNum(dom.sbFdiR, 'fdi_r_inflate'),
  };

  // Tab 4 Propulsion System sub-section (Phase 7)
  if (dom.sbPropType) {
    const mDry = readNum(dom.sbPropMdry, 'propulsion.m_dry_kg');
    const mProp = readNum(dom.sbPropMprop, 'propulsion.m_prop_kg');
    if (mDry <= 0) throw new Error('propulsion.m_dry_kg must be > 0');
    if (mProp < 0) throw new Error('propulsion.m_prop_kg must be >= 0');
    out.propulsion = {
      ...DEFAULT_SCENARIO_FALLBACK.propulsion,
      ...(out.propulsion || {}),
      type: dom.sbPropType.value === 'electric' ? 'electric' : 'chemical',
      m_dry_kg: mDry,
      m_prop_kg: mProp,
      chem_thrust_N: readNum(dom.sbPropCthrust, 'propulsion.chem_thrust_N'),
      chem_isp_s: readNum(dom.sbPropCisp, 'propulsion.chem_isp_s'),
      elec_thrust_N: readNum(dom.sbPropEthrust, 'propulsion.elec_thrust_N'),
      elec_isp_s: readNum(dom.sbPropEisp, 'propulsion.elec_isp_s'),
      r_thr_offset_m: [
        readNum(dom.sbPropOffx, 'propulsion.r_thr_offset_m[0]'),
        readNum(dom.sbPropOffy, 'propulsion.r_thr_offset_m[1]'),
        readNum(dom.sbPropOffz, 'propulsion.r_thr_offset_m[2]'),
      ],
      j2_j3_j4_enabled: Boolean(dom.sbPropJ234?.checked),
    };
  }

  return out;
}

const readBuilderForm = collectScenarioFromModal;

function openScenarioModal() {
  if (!dom.scenarioModal) return;
  let current = state.activeScenario || DEFAULT_SCENARIO_FALLBACK;
  if (state.liveEngine && typeof state.liveEngine.exportScenario === 'function') {
    try {
      current = state.liveEngine.exportScenario();
    } catch {
      // keep fallback
    }
  }
  populateModalFromScenario(current);
  setModalTab(state.modalTab || 'orbit');
  dom.scenarioModal.classList.remove('hidden');
  state.modalOpen = true;
}

function closeScenarioModal() {
  if (!dom.scenarioModal) return;
  dom.scenarioModal.classList.add('hidden');
  state.modalOpen = false;
}

async function saveScenarioToDisk() {
  let scen;
  try {
    scen = collectScenarioFromModal();
  } catch (err) {
    dom.sbStatusMsg.textContent = err.message;
    dom.sbStatusMsg.className = 'sb-status-msg mono';
    return;
  }

  dom.btnSbSave.disabled = true;
  try {
    const resp = await fetch('/api/scenarios', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(scen),
    });
    const res = await resp.json().catch(() => ({}));
    if (!resp.ok || !res.ok) {
      throw new Error(res.error || `HTTP ${resp.status}`);
    }
    await fetchScenariosList(scen.id);
    dom.sbStatusMsg.textContent = `Saved scenarios/${scen.id}.json`;
    dom.sbStatusMsg.className = 'sb-status-msg mono ok';
    showToast(`Saved scenarios/${scen.id}.json — ready for MATLAB run_scenario()!`, 'success', 4800);
  } catch (err) {
    dom.sbStatusMsg.textContent = `Save failed: ${err.message}`;
    dom.sbStatusMsg.className = 'sb-status-msg mono';
    showToast(`Failed to save scenario: ${err.message}`, 'error');
  } finally {
    dom.btnSbSave.disabled = false;
  }
}

function exportScenarioJson() {
  let scen;
  try {
    scen = collectScenarioFromModal();
  } catch (err) {
    dom.sbStatusMsg.textContent = err.message;
    dom.sbStatusMsg.className = 'sb-status-msg mono';
    return;
  }
  const blob = new Blob([JSON.stringify(scen, null, 2) + '\n'], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `${scen.id}.json`;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  showToast(`Exported ${scen.id}.json`, 'info', 2800);
}

function importScenarioJsonFile(file) {
  if (!file) return;
  const reader = new FileReader();
  reader.onload = () => {
    try {
      const parsed = JSON.parse(String(reader.result || '{}'));
      if (!parsed || typeof parsed !== 'object' || !parsed.orbit || !parsed.spacecraft) {
        throw new Error('JSON must contain orbit and spacecraft groups');
      }
      populateModalFromScenario(parsed);
      dom.sbStatusMsg.textContent = `Loaded ${file.name} into Scenario Builder`;
      dom.sbStatusMsg.className = 'sb-status-msg mono ok';
      showToast(`Imported ${file.name} into Scenario Builder`, 'info', 3000);
    } catch (err) {
      dom.sbStatusMsg.textContent = `Import error: ${err.message}`;
      dom.sbStatusMsg.className = 'sb-status-msg mono';
      showToast(`Import failed: ${err.message}`, 'error');
    }
  };
  reader.readAsText(file);
}

function wireUI() {
  // Primary Engine Switcher (LIVE SANDBOX vs MATLAB REPLAY)
  dom.engineTabs.addEventListener('click', (e) => {
    const btn = e.target.closest('.seg-btn');
    if (btn && btn.dataset.engine) setEngine(btn.dataset.engine);
  });

  // Cockpit Drawer Toggle & Close
  dom.btnToggleCockpit.addEventListener('click', () => setCockpitOpen(!state.cockpitOpen));
  dom.btnCloseCockpit.addEventListener('click', () => setCockpitOpen(false));

  // Replay Mode tabs
  dom.modeTabs.addEventListener('click', (e) => {
    const btn = e.target.closest('.seg-btn');
    if (btn) setMode(Number(btn.dataset.mode));
  });

  // View tabs
  dom.viewTabs.addEventListener('click', (e) => {
    const btn = e.target.closest('.seg-btn');
    if (btn) setView(btn.dataset.view);
  });

  // Reset camera button
  dom.btnResetCam.addEventListener('click', () => resetCameras(true));

  // Collapsible Layer Controls
  dom.btnToggleLayers.addEventListener('click', () => {
    const collapsed = dom.layersPanel.classList.contains('collapsed');
    setLayersCollapsed(!collapsed);
  });

  // Layer Checkboxes
  const layerMap = [
    [dom.chkDipole, 'dipole'],
    [dom.chkUmbra, 'umbra'],
    [dom.chkFov, 'fov'],
    [dom.chkWireframe, 'wireframe'],
    [dom.chkVectors, 'vectors'],
    [dom.chkOsculating, 'osculating'],
    [dom.chkAutoOrbit, 'autoOrbit'],
  ];
  for (const [el, key] of layerMap) {
    if (!el) continue;
    el.addEventListener('change', () => {
      state.layers[key] = el.checked;
      applyLayerVisibility();
      if (state.engine === 'live' && state.liveEngine) {
        const snap = state.liveEngine.getSnapshot();
        if (key === 'osculating') updateLiveOsculatingOrbitVisual(snap, true);
        updateLiveScene(snap);
      } else {
        updateSimulationAtTime(state.simTime);
      }
    });
  }

  // Phase 7: Propulsion & Orbital GNC Cockpit Wiring
  if (dom.propEngineToggle) {
    dom.propEngineToggle.addEventListener('click', (e) => {
      const btn = e.target.closest('.prop-eng-btn');
      if (!btn || !state.liveEngine) return;
      const pType = btn.dataset.propType;
      if (typeof state.liveEngine.setPropulsionType === 'function') {
        state.liveEngine.setPropulsionType(pType);
      }
      syncCockpitFromEngine();
      updateLiveScene(state.liveEngine.getSnapshot());
    });
  }

  if (dom.btnPropRefuel) {
    dom.btnPropRefuel.addEventListener('click', () => {
      if (!state.liveEngine) return;
      if (typeof state.liveEngine.refuel === 'function') {
        state.liveEngine.refuel();
      }
      syncCockpitFromEngine();
      const snap = state.liveEngine.getSnapshot();
      updateLiveOsculatingOrbitVisual(snap, true);
      updateLiveScene(snap);
      showToast('⛽ Propellant tank refueled to 100%', 'info', 2400);
    });
  }

  const onManeuverClick = (e) => {
    const btn = e.target.closest('[data-maneuver]');
    if (!btn || !state.liveEngine) return;
    const man = btn.dataset.maneuver;
    if (typeof state.liveEngine.startManeuver === 'function') {
      state.liveEngine.startManeuver(man);
    }
    syncCockpitFromEngine();
    const snap = state.liveEngine.getSnapshot();
    updateLiveOsculatingOrbitVisual(snap, true);
    updateLiveScene(snap);
  };
  if (dom.propManeuverGrid) dom.propManeuverGrid.addEventListener('click', onManeuverClick);
  if (dom.propManualChips) dom.propManualChips.addEventListener('click', onManeuverClick);

  // Play / Pause
  dom.btnPlay.addEventListener('click', () => setPlaying(!state.playing));

  // LIVE SANDBOX Controls
  dom.liveAdcsModes.addEventListener('click', (e) => {
    const btn = e.target.closest('.cmode-btn');
    if (!btn || !state.liveEngine) return;
    state.liveEngine.setMode(btn.dataset.adcs);
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  });

  const onTargetSliderInput = () => {
    if (!state.liveEngine) return;
    const r = Number(dom.sliderRoll.value);
    const p = Number(dom.sliderPitch.value);
    const y = Number(dom.sliderYaw.value);
    state.liveEngine.setTargetEulerDeg(r, p, y);
    if (state.liveEngine.controls.adcsMode !== 'custom') {
      state.liveEngine.setMode('custom');
    }
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  };
  dom.sliderRoll.addEventListener('input', onTargetSliderInput);
  dom.sliderPitch.addEventListener('input', onTargetSliderInput);
  dom.sliderYaw.addEventListener('input', onTargetSliderInput);

  dom.btnZeroTarget.addEventListener('click', () => {
    if (!state.liveEngine) return;
    state.liveEngine.setTargetEulerDeg(0, 0, 0);
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  });

  dom.chkRateLimit.addEventListener('change', () => {
    if (!state.liveEngine) return;
    state.liveEngine.controls.rateLimitEnabled = dom.chkRateLimit.checked;
  });

  // Live Fault Matrix
  dom.faultMatrix.addEventListener('click', (e) => {
    const btn = e.target.closest('.fbtn');
    if (!btn || !state.liveEngine) return;
    state.liveEngine.setFault(btn.dataset.axis, btn.dataset.fault);
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  });

  // Live FDI Toggle
  dom.btnFdiToggle.addEventListener('click', () => {
    if (!state.liveEngine) return;
    state.liveEngine.setFdiEnabled(!state.liveEngine.controls.fdiEnabled);
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  });

  // Star Tracker Mode Toggle
  dom.stModeToggle.addEventListener('click', (e) => {
    const btn = e.target.closest('.mseg-btn');
    if (!btn || !state.liveEngine) return;
    state.liveEngine.controls.starTrackerMode = btn.dataset.st;
    state.liveEngine._evalStarTrackerStatus(state.liveEngine._env);
    state.liveEngine._refreshSnapshotOnly();
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  });

  // Action Buttons (Cockpit + Bottom Quick Chips)
  const onKickTumble = () => {
    if (!state.liveEngine) return;
    state.liveEngine.kickTumble();
    updateLiveScene(state.liveEngine.getSnapshot());
  };
  const onImpulseKick = () => {
    if (!state.liveEngine) return;
    state.liveEngine.impulseKick();
    updateLiveScene(state.liveEngine.getSnapshot());
  };
  const onJumpEclipse = () => {
    if (!state.liveEngine) return;
    state.liveEngine.jumpToEclipse();
    updateLiveScene(state.liveEngine.getSnapshot());
  };
  const onResetNadir = () => triggerLiveReset('nadir_acq');

  dom.btnKickTumble.addEventListener('click', onKickTumble);
  dom.btnImpulseKick.addEventListener('click', onImpulseKick);
  dom.btnJumpEclipse.addEventListener('click', onJumpEclipse);
  dom.btnResetNadir.addEventListener('click', onResetNadir);
  dom.btnQuickTumble.addEventListener('click', onKickTumble);
  dom.btnQuickEclipse.addEventListener('click', onJumpEclipse);
  dom.btnQuickReset.addEventListener('click', onResetNadir);

  dom.chkDisturbances.addEventListener('change', () => {
    if (!state.liveEngine) return;
    state.liveEngine.controls.disturbancesEnabled = dom.chkDisturbances.checked;
  });

  // Live Gain Sliders
  dom.sliderKp.addEventListener('input', () => {
    if (!state.liveEngine) return;
    const v = Number(dom.sliderKp.value);
    state.liveEngine.controls.kp = v * 1e-4;
    dom.valGainKp.textContent = `${v.toFixed(1)}e-4`;
  });
  dom.sliderKd.addEventListener('input', () => {
    if (!state.liveEngine) return;
    const v = Number(dom.sliderKd.value);
    state.liveEngine.controls.kd = v * 1e-3;
    dom.valGainKd.textContent = `${v.toFixed(1)}e-3`;
  });
  dom.sliderBdot.addEventListener('input', () => {
    if (!state.liveEngine) return;
    const v = Number(dom.sliderBdot.value);
    state.liveEngine.controls.bdotGain = v * 1e-5;
    dom.valGainBdot.textContent = `${v.toFixed(1)}e-5`;
  });

  // FSW Backend Switch (JS float64 vs ANSI C99 SIL Live)
  dom.fswBackendToggle.addEventListener('click', (e) => {
    const btn = e.target.closest('.sil-btn');
    if (!btn || btn.disabled || !state.liveEngine) return;
    const useC99 = btn.dataset.backend === 'c99';
    state.liveEngine.setUseC99Sil(useC99);
    syncCockpitFromEngine();
    updateLiveScene(state.liveEngine.getSnapshot());
  });

  // Live Time-Warp Speeds
  dom.liveSpeedButtons.addEventListener('click', (e) => {
    const btn = e.target.closest('.spd-btn');
    if (btn) setLiveSpeed(Number(btn.dataset.speed));
  });

  // Live Right Chart Sub-Tabs
  dom.liveRightChartTabs.addEventListener('click', (e) => {
    const btn = e.target.closest('.ctab-btn');
    if (btn && btn.dataset.chart) setLiveRightChart(btn.dataset.chart);
  });

  // MATLAB REPLAY Controls
  dom.scrubber.addEventListener('input', () => {
    state.simTime = Number(dom.scrubber.value);
    updateSimulationAtTime(state.simTime);
  });

  dom.speedButtons.addEventListener('click', (e) => {
    const btn = e.target.closest('.spd-btn');
    if (btn) setSpeed(Number(btn.dataset.speed));
  });

  dom.bookmarkButtons.addEventListener('click', (e) => {
    const btn = e.target.closest('.bm-btn');
    if (!btn) return;
    const key = btn.dataset.bm;
    if (key in state.bookmarks) {
      if (key === 'switch' && state.mode !== 2) setMode(2);
      else if ((key === 'f1' || key === 'f3') && state.mode !== 3) setMode(3);

      state.simTime = state.bookmarks[key];
      updateSimulationAtTime(state.simTime);
    }
  });

  // Interactive seek on both charts (Replay mode)
  bindChartSeek(dom.chartLeftCanvas);
  bindChartSeek(dom.chartRightCanvas);

  // Phase 6: Top-Bar Preset Selector & 4-Tab Scenario Builder Modal Wiring
  if (dom.selScenario) {
    dom.selScenario.addEventListener('change', () => {
      const id = dom.selScenario.value;
      if (id) loadAndApplyScenarioById(id);
    });
  }
  if (dom.btnScenarioBuilder) {
    dom.btnScenarioBuilder.addEventListener('click', () => openScenarioModal());
  }
  if (dom.btnSbClose) {
    dom.btnSbClose.addEventListener('click', () => closeScenarioModal());
  }
  if (dom.scenarioModal) {
    dom.scenarioModal.addEventListener('click', (e) => {
      if (e.target === dom.scenarioModal) closeScenarioModal();
    });
  }
  if (dom.sbTabs) {
    dom.sbTabs.addEventListener('click', (e) => {
      const btn = e.target.closest('.sb-tab');
      if (btn && btn.dataset.tab) setModalTab(btn.dataset.tab);
    });
  }
  if (dom.sbPresetLoad) {
    dom.sbPresetLoad.addEventListener('change', async () => {
      const id = dom.sbPresetLoad.value;
      if (!id) return;
      try {
        const resp = await fetch(`/api/scenarios/${encodeURIComponent(id)}`);
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        const scen = await resp.json();
        populateModalFromScenario(scen);
        dom.sbStatusMsg.textContent = `Loaded preset "${id}"`;
        dom.sbStatusMsg.className = 'sb-status-msg mono ok';
      } catch (err) {
        dom.sbStatusMsg.textContent = `Load error: ${err.message}`;
        dom.sbStatusMsg.className = 'sb-status-msg mono';
      }
    });
  }
  if (dom.sbClassBtns) {
    dom.sbClassBtns.addEventListener('click', (e) => {
      const btn = e.target.closest('.seg-btn');
      if (btn && btn.dataset.class) setModalSatClass(btn.dataset.class);
    });
  }
  if (dom.btnSbFillClass) {
    dom.btnSbFillClass.addEventListener('click', () => fillTypicalClassSpecs(state.modalSatClass));
  }
  for (const el of [dom.sbAltKm, dom.sbRhoOverride, dom.sbStEarthKoz]) {
    if (el) el.addEventListener('input', updateDerivedPreview);
  }
  if (dom.btnSbApply) {
    dom.btnSbApply.addEventListener('click', () => {
      try {
        const scen = collectScenarioFromModal();
        applyScenarioToLive(scen);
        closeScenarioModal();
      } catch (err) {
        dom.sbStatusMsg.textContent = err.message;
        dom.sbStatusMsg.className = 'sb-status-msg mono';
      }
    });
  }
  if (dom.btnSbSave) {
    dom.btnSbSave.addEventListener('click', () => saveScenarioToDisk());
  }
  if (dom.btnSbExport) {
    dom.btnSbExport.addEventListener('click', () => exportScenarioJson());
  }
  if (dom.btnSbImport && dom.sbImportFile) {
    dom.btnSbImport.addEventListener('click', () => {
      dom.sbImportFile.value = '';
      dom.sbImportFile.click();
    });
    dom.sbImportFile.addEventListener('change', () => {
      const file = dom.sbImportFile.files?.[0];
      if (file) importScenarioJsonFile(file);
    });
  }

  // Keyboard shortcuts
  window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && state.modalOpen) {
      e.preventDefault();
      closeScenarioModal();
      return;
    }
    if (state.modalOpen) return;
    if (
      (e.target.tagName === 'INPUT' && e.target.type !== 'range') ||
      e.target.tagName === 'SELECT' ||
      e.target.tagName === 'TEXTAREA'
    ) {
      return;
    }
    if (e.code === 'Space') {
      e.preventDefault();
      setPlaying(!state.playing);
    } else if (e.key === 'r' || e.key === 'R') {
      resetCameras(true);
    } else if ((e.key === 'c' || e.key === 'C') && state.engine === 'live') {
      setCockpitOpen(!state.cockpitOpen);
    } else if ((e.key === 's' || e.key === 'S') && state.engine === 'live') {
      openScenarioModal();
    } else if (state.engine === 'replay') {
      if (e.key === '1') setMode(1);
      else if (e.key === '2') setMode(2);
      else if (e.key === '3') setMode(3);
      else if (e.key === 'ArrowRight') {
        state.simTime = Math.min(state.duration, state.simTime + 30);
        updateSimulationAtTime(state.simTime);
      } else if (e.key === 'ArrowLeft') {
        state.simTime = Math.max(0, state.simTime - 30);
        updateSimulationAtTime(state.simTime);
      }
    }
  });
}

// ============================================================================
// Single-Canvas Dual-Scissor 60 FPS Render Loop
// ============================================================================
function resizeRendererIfNeeded() {
  const rect = dom.stage.getBoundingClientRect();
  const w = Math.max(1, Math.floor(rect.width));
  const h = Math.max(1, Math.floor(rect.height));
  renderer.getSize(_sizeVec);
  if (_sizeVec.x !== w || _sizeVec.y !== h) {
    renderer.setSize(w, h, false);
  }
  return { stageRect: rect, stageH: h };
}

function renderViewport(paneEl, scene, camera, controls, stageRect, stageH) {
  const r = paneEl.getBoundingClientRect();
  if (r.width < 2 || r.height < 2) return;

  const left = Math.round(r.left - stageRect.left);
  const width = Math.round(r.width);
  const height = Math.round(r.height);
  const bottom = Math.round(stageH - (r.bottom - stageRect.top));

  const aspect = width / height;
  // Preserve generous horizontal framing when Cockpit drawer narrows split panes (aspect < 1.05)
  const baseFov = 42;
  const effFov =
    aspect < 1.05
      ? Math.min(
          54,
          RAD2DEG * 2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(baseFov / 2)) * (1.05 / Math.max(0.65, aspect)))
        )
      : baseFov;
  if (Math.abs(camera.fov - effFov) > 0.05 || Math.abs(camera.aspect - aspect) > 1e-4) {
    camera.fov = effFov;
    camera.aspect = aspect;
    camera.updateProjectionMatrix();
  }

  renderer.setViewport(left, bottom, width, height);
  renderer.setScissor(left, bottom, width, height);
  controls.update();
  renderer.render(scene, camera);
}

function animate(now) {
  requestAnimationFrame(animate);

  const dtReal = Math.min(0.1, (now - state.lastAnimTime) / 1000);
  state.lastAnimTime = now;

  if (state.loaded) {
    if (state.engine === 'live' && state.liveEngine) {
      if (state.playing) {
        // Non-blocking step driver: sync fast-path in JS mode, non-reentrant async in C99 SIL mode
        const maxSubsteps = state.liveSpeed >= 100 ? 80 : state.liveSpeed >= 50 ? 40 : 25;
        state.liveEngine.stepFrame(dtReal * state.liveSpeed, maxSubsteps).catch(() => {});
      }
      const snap = state.liveEngine.getSnapshot();
      if (snap) {
        updateLiveScene(snap);
      }
    } else if (state.engine === 'replay' && state.replayReady && state.playing) {
      state.simTime += dtReal * state.speed;
      if (state.simTime > state.duration) {
        state.simTime = state.simTime % state.duration;
      }
      updateSimulationAtTime(state.simTime);
    }
  }

  const { stageRect, stageH } = resizeRendererIfNeeded();
  renderer.setClearColor(0x020611, 1);

  if (state.view === 'split' || state.view === 'cubesat') {
    renderViewport(dom.paneOrbit, sceneOrbit, cameraOrbit, controlsOrbit, stageRect, stageH);
  }
  if (state.view === 'split' || state.view === 'earth') {
    renderViewport(dom.paneEarth, sceneEarth, cameraEarth, controlsEarth, stageRect, stageH);
  }

  state.fpsFrames += 1;
  if (now - state.fpsLastTime >= 500) {
    const fps = Math.round((state.fpsFrames * 1000) / (now - state.fpsLastTime));
    dom.fpsPill.textContent = `${fps} FPS`;
    state.fpsFrames = 0;
    state.fpsLastTime = now;
  }
}

// ============================================================================
// Bootstrap Application
// ============================================================================
async function loadTextureAsync(loader, url, isSRGB) {
  return new Promise((resolve, reject) => {
    loader.load(
      url,
      (tex) => {
        tex.colorSpace = isSRGB ? THREE.SRGBColorSpace : THREE.NoColorSpace;
        tex.wrapS = THREE.RepeatWrapping;
        tex.wrapT = THREE.ClampToEdgeWrapping;
        tex.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
        resolve(tex);
      },
      undefined,
      (err) => reject(new Error(`Failed to load texture ${url}: ${err?.message || err}`))
    );
  });
}

async function querySilStatus() {
  if (!state.liveEngine) return;
  const info = await state.liveEngine.getSilStatus();
  state.silStatus = info || { available: false };
  const c99Btn = dom.fswBackendToggle.querySelector('[data-backend="c99"]');
  if (info && info.available) {
    dom.silDot.className = 'sil-dot ready';
    dom.silStatusText.textContent = `C99 Ready · ${info.c99_loc || 1757} LOC · ${info.malloc_count ?? 0} mallocs`;
    if (c99Btn) c99Btn.disabled = false;
  } else {
    dom.silDot.className = 'sil-dot offline';
    dom.silStatusText.textContent = 'C99 daemon unavailable (JS mode)';
    if (c99Btn) c99Btn.disabled = true;
  }
}

async function bootstrap() {
  initThree();
  state.liveEngine = new LiveCubeSatEngine({ preset: 'nadir_acq', apiBase: '' });
  wireUI();
  syncCockpitFromEngine();

  requestAnimationFrame(animate);

  try {
    dom.loaderSub.textContent = 'Fetching Earth satellite textures, MATLAB telemetry & SIL status...';

    const texLoader = new THREE.TextureLoader();
    const [resp, dayTex, specTex] = await Promise.all([
      fetch('/data/mission_telemetry.json'),
      loadTextureAsync(texLoader, '/data/earth_texture.png', true),
      loadTextureAsync(texLoader, '/data/earth_spec.png', false),
    ]);

    let data = null;
    if (resp.ok) {
      data = await resp.json();
      state.data = data;
      precomputeTelemetry(data);
      state.replayReady = true;
    }

    buildEarthAndOrbitAssets(data, dayTex, specTex);

    state.loaded = true;
    state.simTime = 0;

    // Default to LIVE SANDBOX (2x warp, Nadir capture, Cockpit open on >=1280px, Layers compact)
    setView('split');
    setSpeed(60);
    setLiveSpeed(2);
    setPlaying(true);
    setLayersCollapsed(state.cockpitOpen);
    setEngine('live');

    // Query Native ANSI C99 SIL daemon availability & Scenario presets without blocking boot
    querySilStatus();
    fetchScenariosList(state.activeScenarioId).then(() => {
      if (state.liveEngine && typeof state.liveEngine.exportScenario === 'function') {
        state.activeScenario = state.liveEngine.exportScenario();
        state.activeScenarioId = state.activeScenario.id || state.activeScenarioId;
        if (dom.selScenario && [...dom.selScenario.options].some((o) => o.value === state.activeScenarioId)) {
          dom.selScenario.value = state.activeScenarioId;
        }
      } else {
        state.activeScenario = deepClone(DEFAULT_SCENARIO_FALLBACK);
      }
    });

    dom.loadingOverlay.classList.add('fade-out');
    setTimeout(() => dom.loadingOverlay.classList.add('hidden'), 280);
  } catch (err) {
    console.error('[web_sim] Bootstrap error:', err);
    dom.loaderTitle.textContent = 'MISSION TELEMETRY LOAD ERROR';
    dom.loaderSub.textContent =
      `${err.message}. Ensure visualization/data/ assets exist and reload.`;
  }
}

window.addEventListener('resize', () => {
  if (!state.loaded) return;
  if (state.engine === 'live' && state.liveEngine) {
    renderLiveCharts(state.liveEngine.getSnapshot());
  } else if (state.replayReady) {
    renderCharts(state.simTime);
  }
});

bootstrap();
