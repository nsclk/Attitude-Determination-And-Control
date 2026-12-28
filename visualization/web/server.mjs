#!/usr/bin/env node
/**
 * Zero-dependency Node.js HTTP static server + Native ANSI C99 SIL Bridge
 * for the 60 FPS Three.js CubeSat ADCS Mission Control Simulator.
 *
 * Serves `visualization/` on http://localhost:8765 (configurable via PORT env):
 *   /                -> 302 redirect to /web/index.html
 *   /web/*           -> visualization/web/*
 *   /data/*          -> visualization/data/*
 *   /node_modules/*  -> visualization/web/node_modules/*
 *   /favicon.ico     -> 204 No Content
 *
 * Native ANSI C99 SIL JSON API:
 *   GET  /api/sil_status    -> Daemon availability, C99 metrics, call stats
 *   POST /api/fsw_step      -> Single step { args: [136 doubles] } or
 *                              Batch { batch|steps: [ [136 doubles], ... ] }
 *
 * Parametric Scenario JSON API (backed by <project_root>/scenarios/*.json):
 *   GET  /api/scenarios     -> List all scenarios (default_1u_leo_512km first)
 *   GET  /api/scenarios/:id -> Load a single scenario JSON by sanitized ID
 *   POST /api/scenarios     -> Validate & atomically save scenario JSON to disk
 */

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
import readline from 'node:readline';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const VIZ_ROOT = path.resolve(__dirname, '..');
const PROJECT_ROOT = path.resolve(VIZ_ROOT, '..');
const WEB_DIR = path.resolve(__dirname);
const DATA_DIR = path.resolve(VIZ_ROOT, 'data');
const NODE_MODULES_DIR = path.resolve(WEB_DIR, 'node_modules');
const SCENARIOS_DIR = path.resolve(PROJECT_ROOT, 'scenarios');

const DAEMON_REL_PATH = 'embedded/fsw_sil_daemon';
const DAEMON_BIN = path.resolve(PROJECT_ROOT, DAEMON_REL_PATH);
const IN_DOUBLES = 136;
const OUT_DOUBLES = 103;
const C99_LOC = 1757;
const MALLOC_COUNT = 0;
const MAX_BODY_BYTES = 10 * 1024 * 1024; // 10 MB ceiling for batch requests
const MAX_SCENARIO_BODY_BYTES = 256 * 1024; // 256 KB ceiling for scenario JSON
const STEP_TIMEOUT_MS = 5000;
const SCENARIO_ID_RE = /^[a-zA-Z0-9_-]{1,64}$/;
const DEFAULT_SCENARIO_ID = 'default_1u_leo_512km';
const REQUIRED_SCENARIO_GROUPS = [
  'orbit',
  'spacecraft',
  'initial',
  'sensors',
  'actuators',
  'control_estimation',
];

const PORT = Number(process.env.PORT || 8765);
const HOST = process.env.HOST || '127.0.0.1';

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.mjs': 'application/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.svg': 'image/svg+xml',
  '.ico': 'image/x-icon',
  '.wasm': 'application/wasm',
  '.glsl': 'text/plain; charset=utf-8',
  '.txt': 'text/plain; charset=utf-8',
};

/**
 * Persistent child-process manager for `embedded/fsw_sil_daemon` with
 * strict FIFO request serialization and automatic crash recovery.
 */
class SilDaemonBridge {
  constructor(binaryPath) {
    this.binaryPath = binaryPath;
    this.proc = null;
    this.rl = null;
    this.shuttingDown = false;
    this.inFlight = null;
    this.queueTail = Promise.resolve();
    this.restartTimer = null;
    this.restartAttempts = 0;
    this.totalCalls = 0;
    this.totalUs = 0;
  }

  binaryExists() {
    try {
      fs.accessSync(this.binaryPath, fs.constants.X_OK);
      return true;
    } catch {
      return false;
    }
  }

  isAvailable() {
    return !this.shuttingDown && this.binaryExists();
  }

  getStatus() {
    const avg = this.totalCalls > 0 ? this.totalUs / this.totalCalls : 0;
    return {
      available: this.isAvailable(),
      binary: DAEMON_REL_PATH,
      c99_loc: C99_LOC,
      malloc_count: MALLOC_COUNT,
      total_calls: this.totalCalls,
      avg_us_per_step: Number(avg.toFixed(4)),
    };
  }

  start() {
    if (this.shuttingDown || this.proc) {
      return Boolean(this.proc);
    }
    if (!this.binaryExists()) {
      console.warn(`[web_sim] C99 SIL binary not found or not executable: ${this.binaryPath}`);
      return false;
    }

    const proc = spawn(this.binaryPath, [], {
      cwd: PROJECT_ROOT,
      stdio: ['pipe', 'pipe', 'pipe'],
    });
    this.proc = proc;

    const rl = readline.createInterface({
      input: proc.stdout,
      crlfDelay: Infinity,
    });
    this.rl = rl;

    rl.on('line', (line) => {
      const active = this.inFlight;
      if (!active) {
        return;
      }
      this.inFlight = null;
      clearTimeout(active.timer);
      active.resolve(line);
    });

    proc.stderr.on('data', (chunk) => {
      const msg = chunk.toString('utf8').trim();
      if (msg) {
        console.error(`[fsw_sil_daemon] ${msg}`);
      }
    });

    proc.stdin.on('error', (err) => {
      if (this.inFlight) {
        const active = this.inFlight;
        this.inFlight = null;
        clearTimeout(active.timer);
        active.reject(new Error(`SIL daemon stdin error: ${err.message}`));
      }
    });

    proc.on('error', (err) => {
      console.error(`[web_sim] Failed to spawn SIL daemon: ${err.message}`);
      this._handleExit(proc, -1, null);
    });

    proc.on('exit', (code, signal) => {
      this._handleExit(proc, code, signal);
    });

    this.restartAttempts = 0;
    return true;
  }

  _handleExit(exitedProc, code, signal) {
    if (this.proc !== exitedProc) {
      return;
    }
    if (this.rl) {
      this.rl.close();
      this.rl = null;
    }
    this.proc = null;

    if (this.inFlight) {
      const active = this.inFlight;
      this.inFlight = null;
      clearTimeout(active.timer);
      active.reject(new Error(`SIL daemon exited unexpectedly (code=${code}, signal=${signal})`));
    }

    if (!this.shuttingDown && this.binaryExists()) {
      this.restartAttempts += 1;
      const delayMs = Math.min(2000, 100 * this.restartAttempts);
      console.warn(
        `[web_sim] SIL daemon exited (code=${code}, signal=${signal}); restarting in ${delayMs}ms...`
      );
      if (this.restartTimer) {
        clearTimeout(this.restartTimer);
      }
      this.restartTimer = setTimeout(() => {
        this.restartTimer = null;
        this.start();
      }, delayMs);
      this.restartTimer.unref();
    }
  }

  _execSingleUnqueued(args) {
    if (!this.isAvailable()) {
      return Promise.reject(new Error('C99 SIL daemon binary unavailable'));
    }
    if (!this.proc && !this.start()) {
      return Promise.reject(new Error('Failed to start C99 SIL daemon'));
    }

    const lineOut = args.join(' ') + '\n';
    const proc = this.proc;

    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        if (this.inFlight && this.inFlight.timer === timer) {
          this.inFlight = null;
          reject(new Error(`SIL daemon timed out after ${STEP_TIMEOUT_MS} ms`));
          // Kill wedged daemon so auto-restart spawns a clean instance
          try {
            proc.kill('SIGKILL');
          } catch {
            // ignore
          }
        }
      }, STEP_TIMEOUT_MS);

      this.inFlight = {
        timer,
        resolve: (line) => {
          const trimmed = line.trim();
          if (trimmed.startsWith('ERR')) {
            reject(new Error(`SIL daemon error: ${trimmed}`));
            return;
          }
          const tokens = trimmed.split(/\s+/);
          if (tokens.length !== OUT_DOUBLES + 1) {
            reject(
              new Error(`SIL daemon returned ${tokens.length} values, expected ${OUT_DOUBLES + 1}`)
            );
            return;
          }
          const out = new Array(OUT_DOUBLES);
          for (let i = 0; i < OUT_DOUBLES; i += 1) {
            const val = Number(tokens[i]);
            if (!Number.isFinite(val)) {
              reject(new Error(`SIL daemon returned non-finite output at index ${i}`));
              return;
            }
            out[i] = val;
          }
          const cUs = Number(tokens[OUT_DOUBLES]);
          if (!Number.isFinite(cUs)) {
            reject(new Error('SIL daemon returned non-finite timing value'));
            return;
          }
          this.totalCalls += 1;
          this.totalUs += cUs;
          resolve({ out, c_us: cUs });
        },
        reject,
      };

      try {
        proc.stdin.write(lineOut, 'utf8');
      } catch (err) {
        if (this.inFlight && this.inFlight.timer === timer) {
          this.inFlight = null;
          clearTimeout(timer);
          reject(new Error(`Failed writing to SIL daemon stdin: ${err.message}`));
        }
      }
    });
  }

  /**
   * Enqueues one 136-double step onto the strict FIFO Promise queue.
   */
  runStep(args) {
    const task = this.queueTail.then(() => this._execSingleUnqueued(args));
    this.queueTail = task.catch(() => {});
    return task;
  }

  /**
   * Enqueues a batch of 136-double steps atomically in order.
   */
  runBatch(stepList) {
    const task = this.queueTail.then(async () => {
      const results = new Array(stepList.length);
      let sumUs = 0;
      for (let i = 0; i < stepList.length; i += 1) {
        const res = await this._execSingleUnqueued(stepList[i]);
        results[i] = res;
        sumUs += res.c_us;
      }
      const avgUs = stepList.length > 0 ? sumUs / stepList.length : 0;
      return { results, avg_c_us: Number(avgUs.toFixed(4)) };
    });
    this.queueTail = task.catch(() => {});
    return task;
  }

  stop() {
    this.shuttingDown = true;
    if (this.restartTimer) {
      clearTimeout(this.restartTimer);
      this.restartTimer = null;
    }
    if (!this.proc) {
      return;
    }
    const proc = this.proc;
    this.proc = null;
    if (this.rl) {
      this.rl.close();
      this.rl = null;
    }
    if (this.inFlight) {
      const active = this.inFlight;
      this.inFlight = null;
      clearTimeout(active.timer);
      active.reject(new Error('Server shutting down'));
    }
    try {
      proc.stdin.end();
    } catch {
      // ignore
    }
    try {
      proc.kill('SIGTERM');
    } catch {
      // ignore
    }
    setTimeout(() => {
      if (proc.exitCode === null && proc.signalCode === null) {
        try {
          proc.kill('SIGKILL');
        } catch {
          // ignore
        }
      }
    }, 500).unref();
  }
}

const silBridge = new SilDaemonBridge(DAEMON_BIN);
silBridge.start();

function sendJson(res, statusCode, payload, headOnly = false) {
  const body = JSON.stringify(payload);
  res.writeHead(statusCode, {
    'Content-Type': 'application/json; charset=utf-8',
    'Content-Length': Buffer.byteLength(body),
    'Cache-Control': 'no-store',
    'X-Content-Type-Options': 'nosniff',
  });
  if (headOnly) {
    res.end();
  } else {
    res.end(body);
  }
}

function readJsonBody(req, maxBytes = MAX_BODY_BYTES) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let totalBytes = 0;
    let settled = false;

    req.on('data', (chunk) => {
      if (settled) {
        return;
      }
      totalBytes += chunk.length;
      if (totalBytes > maxBytes) {
        settled = true;
        const err = new Error(`Request body too large (max ${maxBytes} bytes)`);
        err.statusCode = 413;
        reject(err);
        req.resume();
        return;
      }
      chunks.push(chunk);
    });

    req.on('end', () => {
      if (settled) {
        return;
      }
      settled = true;
      const raw = Buffer.concat(chunks).toString('utf8');
      if (!raw.trim()) {
        const err = new Error('Empty JSON body');
        err.statusCode = 400;
        reject(err);
        return;
      }
      try {
        resolve(JSON.parse(raw));
      } catch {
        const err = new Error('Invalid JSON body');
        err.statusCode = 400;
        reject(err);
      }
    });

    req.on('error', (err) => {
      if (!settled) {
        settled = true;
        err.statusCode = 400;
        reject(err);
      }
    });
  });
}

function validateArgs136(arr, label = 'args') {
  if (!Array.isArray(arr) || arr.length !== IN_DOUBLES) {
    return `${label} must be an array of exactly ${IN_DOUBLES} numbers (got ${
      Array.isArray(arr) ? arr.length : typeof arr
    })`;
  }
  for (let i = 0; i < IN_DOUBLES; i += 1) {
    const v = arr[i];
    if (typeof v !== 'number' || !Number.isFinite(v)) {
      return `${label}[${i}] must be a finite number`;
    }
  }
  return null;
}

function isPlainObject(v) {
  return Boolean(v) && typeof v === 'object' && !Array.isArray(v);
}

function isFiniteNumber(v) {
  return typeof v === 'number' && Number.isFinite(v);
}

function isFiniteVec3(v) {
  return Array.isArray(v) && v.length === 3 && isFiniteNumber(v[0]) && isFiniteNumber(v[1]) && isFiniteNumber(v[2]);
}

function validateFiniteNumbersRecursive(value, pathLabel) {
  if (typeof value === 'number') {
    if (!Number.isFinite(value)) {
      return `${pathLabel} must be a finite number`;
    }
    return null;
  }
  if (Array.isArray(value)) {
    for (let i = 0; i < value.length; i += 1) {
      const err = validateFiniteNumbersRecursive(value[i], `${pathLabel}[${i}]`);
      if (err) return err;
    }
    return null;
  }
  if (isPlainObject(value)) {
    for (const [k, v] of Object.entries(value)) {
      const err = validateFiniteNumbersRecursive(v, `${pathLabel}.${k}`);
      if (err) return err;
    }
  }
  return null;
}

function validateScenarioPayload(body) {
  if (!isPlainObject(body)) {
    return 'Scenario payload must be a JSON object';
  }
  if (typeof body.id !== 'string' || !SCENARIO_ID_RE.test(body.id)) {
    return 'Scenario "id" must match ^[a-zA-Z0-9_-]{1,64}$';
  }
  if (body.name !== undefined && (typeof body.name !== 'string' || !body.name.trim())) {
    return 'Scenario "name" must be a non-empty string when provided';
  }

  for (const group of REQUIRED_SCENARIO_GROUPS) {
    if (!isPlainObject(body[group])) {
      return `Missing or invalid required top-level group "${group}"`;
    }
    const numErr = validateFiniteNumbersRecursive(body[group], group);
    if (numErr) return numErr;
  }

  const { orbit, spacecraft, initial, sensors, actuators, control_estimation: ctrl } = body;

  // Core numeric checks per required group
  if (!isFiniteNumber(orbit.alt_km) || orbit.alt_km <= 0) {
    return 'orbit.alt_km must be a positive finite number';
  }
  if (!isFiniteNumber(orbit.inc_deg)) {
    return 'orbit.inc_deg must be a finite number';
  }
  if (orbit.raan_deg !== undefined && !isFiniteNumber(orbit.raan_deg)) {
    return 'orbit.raan_deg must be a finite number';
  }
  if (orbit.dt_s !== undefined && (!isFiniteNumber(orbit.dt_s) || orbit.dt_s <= 0)) {
    return 'orbit.dt_s must be a positive finite number';
  }
  if (orbit.duration_s !== undefined && (!isFiniteNumber(orbit.duration_s) || orbit.duration_s <= 0)) {
    return 'orbit.duration_s must be a positive finite number';
  }
  if (orbit.sun_eci !== undefined) {
    if (!isFiniteVec3(orbit.sun_eci) || Math.hypot(orbit.sun_eci[0], orbit.sun_eci[1], orbit.sun_eci[2]) < 1e-9) {
      return 'orbit.sun_eci must be a non-zero 3-element array of finite numbers';
    }
  }
  if (
    orbit.rho_atm_override !== undefined &&
    orbit.rho_atm_override !== null &&
    !isFiniteNumber(orbit.rho_atm_override)
  ) {
    return 'orbit.rho_atm_override must be null or a finite number';
  }

  if (
    !isFiniteVec3(spacecraft.J_diag_kgm2) ||
    spacecraft.J_diag_kgm2[0] <= 0 ||
    spacecraft.J_diag_kgm2[1] <= 0 ||
    spacecraft.J_diag_kgm2[2] <= 0
  ) {
    return 'spacecraft.J_diag_kgm2 must be 3 positive finite numbers';
  }
  if (spacecraft.J_offdiag_kgm2 !== undefined) {
    if (!isFiniteVec3(spacecraft.J_offdiag_kgm2)) {
      return 'spacecraft.J_offdiag_kgm2 must be 3 finite numbers';
    }
    const [Jx, Jy, Jz] = spacecraft.J_diag_kgm2;
    const [Jxy, Jxz, Jyz] = spacecraft.J_offdiag_kgm2;
    const m2 = Jx * Jy - Jxy * Jxy;
    const det =
      Jx * (Jy * Jz - Jyz * Jyz) -
      Jxy * (Jxy * Jz - Jyz * Jxz) +
      Jxz * (Jxy * Jyz - Jy * Jxz);
    if (m2 <= 0 || det <= 0) {
      return 'spacecraft inertia tensor must be symmetric positive definite (SPD)';
    }
  }

  if (initial.live_euler_deg !== undefined && !isFiniteVec3(initial.live_euler_deg)) {
    return 'initial.live_euler_deg must be 3 finite numbers';
  }
  if (initial.live_w_deg_s !== undefined && !isFiniteVec3(initial.live_w_deg_s)) {
    return 'initial.live_w_deg_s must be 3 finite numbers';
  }

  if (sensors.mag_sigma_uT !== undefined && (!isFiniteNumber(sensors.mag_sigma_uT) || sensors.mag_sigma_uT <= 0)) {
    return 'sensors.mag_sigma_uT must be a positive finite number';
  }
  if (sensors.mag_bias_uT !== undefined && !isFiniteVec3(sensors.mag_bias_uT)) {
    return 'sensors.mag_bias_uT must be 3 finite numbers';
  }

  if (!isFiniteNumber(actuators.mtq_m_max_Am2) || actuators.mtq_m_max_Am2 <= 0) {
    return 'actuators.mtq_m_max_Am2 must be a positive finite number';
  }
  if (!isFiniteNumber(actuators.rw_T_max_mNm) || actuators.rw_T_max_mNm <= 0) {
    return 'actuators.rw_T_max_mNm must be a positive finite number';
  }
  if (!isFiniteNumber(actuators.rw_h_max_mNms) || actuators.rw_h_max_mNms <= 0) {
    return 'actuators.rw_h_max_mNms must be a positive finite number';
  }

  if (!isFiniteNumber(ctrl.pd_kp) || ctrl.pd_kp < 0) {
    return 'control_estimation.pd_kp must be a non-negative finite number';
  }
  if (!isFiniteNumber(ctrl.pd_kd) || ctrl.pd_kd < 0) {
    return 'control_estimation.pd_kd must be a non-negative finite number';
  }
  if (!isFiniteNumber(ctrl.bdot_gain) || ctrl.bdot_gain < 0) {
    return 'control_estimation.bdot_gain must be a non-negative finite number';
  }

  if (body.faults !== undefined) {
    if (!isPlainObject(body.faults)) {
      return 'faults must be an object when provided';
    }
    const fErr = validateFiniteNumbersRecursive(body.faults, 'faults');
    if (fErr) return fErr;
  }

  return null;
}

function listScenarios() {
  if (!fs.existsSync(SCENARIOS_DIR)) {
    return [];
  }
  const entries = fs.readdirSync(SCENARIOS_DIR, { withFileTypes: true });
  const items = [];
  for (const ent of entries) {
    if (!ent.isFile() || !ent.name.endsWith('.json') || ent.name.startsWith('.')) {
      continue;
    }
    const fullPath = path.join(SCENARIOS_DIR, ent.name);
    try {
      const raw = fs.readFileSync(fullPath, 'utf8');
      const parsed = JSON.parse(raw);
      if (!isPlainObject(parsed)) {
        continue;
      }
      const fallbackId = ent.name.slice(0, -'.json'.length);
      const id = typeof parsed.id === 'string' && SCENARIO_ID_RE.test(parsed.id) ? parsed.id : fallbackId;
      items.push({
        id,
        name: typeof parsed.name === 'string' && parsed.name.trim() ? parsed.name : id,
        description: typeof parsed.description === 'string' ? parsed.description : '',
        class: typeof parsed.spacecraft?.class === 'string' ? parsed.spacecraft.class : '1U',
        alt_km: isFiniteNumber(parsed.orbit?.alt_km) ? parsed.orbit.alt_km : 512.0,
        inc_deg: isFiniteNumber(parsed.orbit?.inc_deg) ? parsed.orbit.inc_deg : 83.0,
        filename: ent.name,
      });
    } catch (err) {
      console.warn(`[web_sim] Skipping unreadable scenario file ${ent.name}: ${err.message}`);
    }
  }

  items.sort((a, b) => {
    if (a.id === DEFAULT_SCENARIO_ID && b.id !== DEFAULT_SCENARIO_ID) return -1;
    if (b.id === DEFAULT_SCENARIO_ID && a.id !== DEFAULT_SCENARIO_ID) return 1;
    return a.id.localeCompare(b.id);
  });

  return items;
}

function extractRawScenarioId(rawUrl) {
  const pathPart = rawUrl.split('?')[0];
  const prefix = '/api/scenarios/';
  if (!pathPart.startsWith(prefix)) {
    return null;
  }
  const rawSegment = pathPart.slice(prefix.length);
  if (!rawSegment) {
    return '';
  }
  let decoded;
  try {
    decoded = decodeURIComponent(rawSegment);
  } catch {
    return { invalid: true };
  }
  if (decoded.includes('/') || decoded.includes('\\') || decoded.includes('..') || !SCENARIO_ID_RE.test(decoded)) {
    return { invalid: true };
  }
  return { id: decoded };
}

async function handleApiRequest(req, res, pathname, method, rawUrl) {
  if (pathname === '/api/sil_status') {
    if (method !== 'GET' && method !== 'HEAD') {
      sendJson(res, 405, { ok: false, error: 'Method Not Allowed' });
      return true;
    }
    sendJson(res, 200, silBridge.getStatus(), method === 'HEAD');
    return true;
  }

  // Check raw URL first for /api/scenarios/:id so dot-segment traversal (e.g. /api/scenarios/../bad)
  // is explicitly rejected with 400 before URL normalization resolves it away!
  const rawScenId = extractRawScenarioId(rawUrl || pathname);
  if (rawScenId && rawScenId.invalid) {
    sendJson(res, 400, { ok: false, error: 'Invalid scenario id (must match ^[a-zA-Z0-9_-]{1,64}$)' });
    return true;
  }

  if (pathname === '/api/scenarios' || pathname === '/api/scenarios/') {
    if (method === 'GET' || method === 'HEAD') {
      try {
        const scenarios = listScenarios();
        sendJson(res, 200, { ok: true, scenarios }, method === 'HEAD');
      } catch (err) {
        sendJson(res, 500, { ok: false, error: err.message });
      }
      return true;
    }

    if (method === 'POST') {
      let body;
      try {
        body = await readJsonBody(req, MAX_SCENARIO_BODY_BYTES);
      } catch (err) {
        sendJson(res, err.statusCode || 400, { ok: false, error: err.message });
        return true;
      }

      const validationErr = validateScenarioPayload(body);
      if (validationErr) {
        sendJson(res, 400, { ok: false, error: validationErr });
        return true;
      }

      const id = body.id;
      const destPath = path.resolve(SCENARIOS_DIR, `${id}.json`);
      if (!destPath.startsWith(SCENARIOS_DIR + path.sep)) {
        sendJson(res, 400, { ok: false, error: 'Invalid scenario destination path' });
        return true;
      }

      const tmpPath = path.resolve(
        SCENARIOS_DIR,
        `.${id}.${process.pid}.${Date.now()}.${Math.random().toString(16).slice(2)}.tmp`
      );
      try {
        fs.mkdirSync(SCENARIOS_DIR, { recursive: true });
        const serialized = JSON.stringify(body, null, 2) + '\n';
        fs.writeFileSync(tmpPath, serialized, 'utf8');
        fs.renameSync(tmpPath, destPath);
        sendJson(res, 200, { ok: true, id, path: `scenarios/${id}.json` });
      } catch (err) {
        try {
          if (fs.existsSync(tmpPath)) fs.unlinkSync(tmpPath);
        } catch {
          // ignore cleanup failure
        }
        sendJson(res, 500, { ok: false, error: `Failed to save scenario: ${err.message}` });
      }
      return true;
    }

    sendJson(res, 405, { ok: false, error: 'Method Not Allowed; use GET or POST' });
    return true;
  }

  if (rawScenId && rawScenId.id) {
    if (method !== 'GET' && method !== 'HEAD') {
      sendJson(res, 405, { ok: false, error: 'Method Not Allowed; use GET' });
      return true;
    }
    const id = rawScenId.id;
    const targetPath = path.resolve(SCENARIOS_DIR, `${id}.json`);
    if (!targetPath.startsWith(SCENARIOS_DIR + path.sep)) {
      sendJson(res, 400, { ok: false, error: 'Invalid scenario id' });
      return true;
    }
    if (!fs.existsSync(targetPath)) {
      sendJson(res, 404, { ok: false, error: `Scenario not found: ${id}` });
      return true;
    }
    try {
      const parsed = JSON.parse(fs.readFileSync(targetPath, 'utf8'));
      sendJson(res, 200, parsed, method === 'HEAD');
    } catch (err) {
      sendJson(res, 500, { ok: false, error: `Failed to parse scenario JSON: ${err.message}` });
    }
    return true;
  }

  if (pathname === '/api/fsw_step') {
    if (method !== 'POST') {
      sendJson(res, 405, { ok: false, error: 'Method Not Allowed; use POST' });
      return true;
    }
    if (!silBridge.isAvailable()) {
      sendJson(res, 503, { ok: false, error: 'Native ANSI C99 SIL daemon is unavailable' });
      return true;
    }

    let body;
    try {
      body = await readJsonBody(req);
    } catch (err) {
      sendJson(res, err.statusCode || 400, { ok: false, error: err.message });
      return true;
    }

    if (!body || typeof body !== 'object') {
      sendJson(res, 400, { ok: false, error: 'Body must be a JSON object' });
      return true;
    }

    // Single-step mode: { args: [136 doubles] }
    if (Array.isArray(body.args)) {
      const errMsg = validateArgs136(body.args, 'args');
      if (errMsg) {
        sendJson(res, 400, { ok: false, error: errMsg });
        return true;
      }
      try {
        const result = await silBridge.runStep(body.args);
        sendJson(res, 200, { ok: true, out: result.out, c_us: result.c_us });
      } catch (err) {
        sendJson(res, 500, { ok: false, error: err.message });
      }
      return true;
    }

    // Batch mode: { batch: [[136 doubles], ...] } or { steps: [[136 doubles], ...] }
    const batchArr = Array.isArray(body.batch)
      ? body.batch
      : Array.isArray(body.steps)
        ? body.steps
        : null;

    if (batchArr) {
      if (batchArr.length === 0) {
        sendJson(res, 200, { ok: true, results: [], avg_c_us: 0 });
        return true;
      }
      for (let i = 0; i < batchArr.length; i += 1) {
        const errMsg = validateArgs136(batchArr[i], `batch[${i}]`);
        if (errMsg) {
          sendJson(res, 400, { ok: false, error: errMsg });
          return true;
        }
      }
      try {
        const { results, avg_c_us } = await silBridge.runBatch(batchArr);
        sendJson(res, 200, { ok: true, results, avg_c_us });
      } catch (err) {
        sendJson(res, 500, { ok: false, error: err.message });
      }
      return true;
    }

    sendJson(res, 400, {
      ok: false,
      error: `Request body must contain "args" ([${IN_DOUBLES} doubles]) or "batch"/"steps" (array of [${IN_DOUBLES} doubles])`,
    });
    return true;
  }

  return false;
}

function safeResolve(baseDir, relPath) {
  const normalized = path.normalize(relPath).replace(/^(\.\.(\/|\\|$))+/, '');
  const fullPath = path.resolve(baseDir, normalized);
  if (!fullPath.startsWith(baseDir + path.sep) && fullPath !== baseDir) {
    return null;
  }
  return fullPath;
}

function resolveRequestPath(urlPathname) {
  let decoded;
  try {
    decoded = decodeURIComponent(urlPathname);
  } catch {
    return { status: 400, error: 'Malformed URL path' };
  }

  if (decoded === '/favicon.ico') {
    return { noContent: true };
  }
  if (decoded === '/' || decoded === '/index.html') {
    return { redirect: '/web/index.html' };
  }
  if (decoded === '/web' || decoded === '/web/') {
    return { redirect: '/web/index.html' };
  }

  let filePath = null;
  if (decoded.startsWith('/web/')) {
    filePath = safeResolve(WEB_DIR, decoded.slice('/web/'.length));
  } else if (decoded.startsWith('/data/')) {
    filePath = safeResolve(DATA_DIR, decoded.slice('/data/'.length));
  } else if (decoded.startsWith('/node_modules/')) {
    filePath = safeResolve(NODE_MODULES_DIR, decoded.slice('/node_modules/'.length));
  } else {
    // Allow clean relative fallback inside visualization/
    filePath = safeResolve(VIZ_ROOT, decoded.replace(/^\/+/, ''));
  }

  if (!filePath) {
    return { status: 403, error: 'Forbidden path' };
  }
  return { filePath };
}

const server = http.createServer((req, res) => {
  if (!req.url) {
    res.writeHead(400, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end('Bad Request');
    return;
  }

  const method = req.method || 'GET';
  const parsed = new URL(req.url, `http://${HOST}:${PORT}`);

  // Native ANSI C99 SIL & Scenario JSON API routes
  const rawPath = req.url.split('?')[0];
  if (parsed.pathname.startsWith('/api/') || rawPath.startsWith('/api/')) {
    handleApiRequest(req, res, parsed.pathname, method, req.url)
      .then((handled) => {
        if (!handled) {
          sendJson(res, 404, { ok: false, error: `Unknown API route: ${parsed.pathname}` });
        }
      })
      .catch((err) => {
        if (!res.headersSent) {
          sendJson(res, 500, { ok: false, error: err ? err.message : 'Internal Server Error' });
        } else {
          res.end();
        }
      });
    return;
  }

  if (method !== 'GET' && method !== 'HEAD') {
    res.writeHead(405, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end('Method Not Allowed');
    return;
  }

  const resolved = resolveRequestPath(parsed.pathname);

  if (resolved.noContent) {
    res.writeHead(204, { 'Cache-Control': 'public, max-age=86400' });
    res.end();
    return;
  }

  if (resolved.redirect) {
    res.writeHead(302, { Location: resolved.redirect });
    res.end();
    return;
  }

  if (resolved.error) {
    res.writeHead(resolved.status, { 'Content-Type': 'text/plain; charset=utf-8' });
    res.end(resolved.error);
    return;
  }

  const targetPath = resolved.filePath;
  fs.stat(targetPath, (err, stat) => {
    if (err || !stat.isFile()) {
      res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
      res.end(`Not Found: ${parsed.pathname}`);
      return;
    }

    const ext = path.extname(targetPath).toLowerCase();
    const mime = MIME_TYPES[ext] || 'application/octet-stream';
    const isImmutablePkg = parsed.pathname.startsWith('/node_modules/');

    res.writeHead(200, {
      'Content-Type': mime,
      'Content-Length': stat.size,
      'Cache-Control': isImmutablePkg ? 'public, max-age=86400' : 'no-cache',
      'X-Content-Type-Options': 'nosniff',
    });

    if (method === 'HEAD') {
      res.end();
      return;
    }

    const stream = fs.createReadStream(targetPath);
    stream.on('error', () => {
      if (!res.headersSent) {
        res.writeHead(500, { 'Content-Type': 'text/plain; charset=utf-8' });
      }
      res.end('Internal Server Error');
    });
    stream.pipe(res);
  });
});

server.on('error', (err) => {
  if (err && err.code === 'EADDRINUSE') {
    console.error(`[web_sim] Port ${PORT} is already in use. Set PORT=<other> to override.`);
  } else {
    console.error('[web_sim] Server error:', err);
  }
  silBridge.stop();
  process.exit(1);
});

server.listen(PORT, HOST, () => {
  const st = silBridge.getStatus();
  console.log(`[web_sim] CubeSat ADCS 3D Mission Control running at http://localhost:${PORT}/web/index.html`);
  console.log(`[web_sim] Serving root: ${VIZ_ROOT}`);
  console.log(
    `[web_sim] Native ANSI C99 SIL Bridge: ${st.available ? 'READY' : 'UNAVAILABLE'} (${st.binary}, ${st.c99_loc} LOC, ${st.malloc_count} mallocs)`
  );
  console.log('[web_sim] Press Ctrl+C to stop cleanly.');
});

function shutdown(signal) {
  console.log(`\n[web_sim] Received ${signal}, shutting down cleanly...`);
  silBridge.stop();
  server.close(() => {
    process.exit(0);
  });
  setTimeout(() => process.exit(0), 1500).unref();
}

process.on('SIGINT', () => shutdown('SIGINT'));
process.on('SIGTERM', () => shutdown('SIGTERM'));
