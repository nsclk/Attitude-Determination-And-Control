# Contributing to Attitude-Determination-And-Control

Thank you for your interest in contributing to the **6-DoF CubeSat ADCS, Dual-Propulsion Orbital GNC & Live 3D WebGL Engineering Suite**! We welcome contributions from aerospace students, astrodynamics researchers, embedded flight-software engineers, and WebGL developers worldwide.

Before participating, please review our [Code of Conduct](CODE_OF_CONDUCT.md) and [Roadmap](ROADMAP.md).

---

## Three Contributor Tracks (Pick Your Entry Point)

### Track 1: Zero-Code / Beginner Contributions (`good first issue`)
No MATLAB license or C compiler required!
* **New Mission Scenarios (`scenarios/<id>.json`):** Design new `1U / 3U / 6U` missions (e.g., 6U Lunar Gateway CubeSat, 2U Very-Low-LEO 300 km EO, Sun-synchronous dusk-dawn constellations) using our unified Schema v1 JSON format or the browser's 4-tab **Scenario Builder** (`Save` / `Export JSON`).
* **Documentation & Localization:** Improve tutorials, equations, API docs, or add translations alongside `README.md` / `README.tr.md`.
* **Verification Benchmarks & Visuals:** Document edge-case parameter sweeps or add educational walkthroughs.

### Track 2: ADCS & Astrodynamics Research (`research`)
Extend the mathematical physics core across MATLAB (`src/`, `adcs/`, `advanced_adcs/`, `orbital_gnc/`) and/or `visualization/web/live_physics.js`:
* **Estimation & FDI:** Invariant EKF (IEKF), Error-State UKF variants, Particle Filters, multi-sensor fault isolation (Star Tracker / Gyro FDI), or online inertia identification.
* **Control:** Sliding-Mode Control (SMC), $H_\infty$ robust control, LQR-LMI, Reinforcement Learning (PPO/SAC) detumbling, or embedded OSQP-based MPC codegen.
* **High-Fidelity Environment & Dynamics:** NRLMSISE-00 / JB2008 atmosphere, EGM96/EGM2008 gravity harmonics, Earth albedo, solar panel flexibility, propellant slosh, or reaction-wheel micro-jitter.
* **Orbital Mechanics & Multi-Spacecraft GNC:** Clohessy–Wiltshire (CW) relative motion, autonomous rendezvous & docking, Lambert targeting, Walker constellation station-keeping, and electric low-thrust optimal control.

### Track 3: Embedded Flight Software, HIL & WebGL Engineering (`embedded-hil`, `webgl`)
* **Embedded Targets & HIL:** Port `embedded/codegen/` (`0-malloc` ANSI C99) to STM32H7, FreeRTOS, Teensy, or Raspberry Pi Pico with UART/CAN/UDP Hardware-in-the-Loop (HIL) bridges and CCSDS telemetry framing.
* **Three.js 60 FPS Cockpit (`visualization/web/`):** Add 2D ground-track projection maps, ground station visibility cones & pass timelines, solar power / battery state-of-charge (SOC) budgets, or multi-satellite constellation rendering.

---

## Non-Negotiable Engineering Conventions

To preserve bit-level equivalence across MATLAB, Simulink, ANSI C99, and Three.js, every PR **must** adhere to these core conventions:

1. **Quaternion Convention (Strict):**
   * Scalar-first **passive** Orbit-to-Body unit quaternion $\mathbf{q} = [q_1;\, q_2;\, q_3;\, q_4]$ with $q_1 = q_s$ and $\mathbf{v}_B = A(\mathbf{q})\mathbf{v}_O$.
   * Passive composition: $A(\mathbf{q}_1 \otimes \mathbf{q}_2) = A(\mathbf{q}_2)A(\mathbf{q}_1)$.
   * Three.js active mapping: `new THREE.Quaternion(q2, q3, q4, q1)` represents $A(\mathbf{q})^T$.
2. **Flight Software Memory Rule (`0-malloc`):**
   * All code under `embedded/codegen/`, `embedded/fsw_sil_daemon.c`, and `advanced_adcs/fsw_adcs_step.m` must have **zero** dynamic memory allocation (`malloc`, `calloc`, `realloc`, `free`) and statically bounded loops/buffers.
3. **Baseline Integrity:**
   * Never break the verified `n = 6` Problem 1–5 baseline (`main_simulation.m`, invariant errors $\le 1.27\times 10^{-15}$) or the default `scenarios/default_1u_leo_512km.json` reference.
4. **Pure English Codebase:**
   * All code, comments, identifiers, JSON keys, and commit messages should be in English (Turkish documentation is maintained in `README.tr.md`).

---

## Local Verification Commands (Run Before Opening a PR)

Every Pull Request automatically runs our 4-job GitHub Actions CI pipeline (`.github/workflows/ci.yml`). You can run the exact same checks locally in seconds — **no MATLAB license required**:

```bash
# 1) Validate all JSON mission scenarios (schema, SPD inertia, physical bounds)
node scripts/ci_validate_scenarios.mjs

# 2) Run headless 6-DoF Three.js physics & propulsion verification (Nadir, Hohmann, Ion, FDI)
node scripts/ci_test_physics.mjs

# 3) Compile & audit ANSI C99 flight software (0-malloc check + live 136->103 SIL daemon smoke test)
bash scripts/ci_test_c99_sil.sh

# 4) Verify all relative Markdown/image/PDF links across docs
python3 scripts/ci_check_links.py
```

If you modified MATLAB modules (and have MATLAB R2022b+ available), also verify:

```matlab
% Static code analysis (0 warnings required on modified files):
checkcode('your_modified_file.m')

% Full verification runners for affected phases:
main_simulation       % Phase 1: Problem 1-5 invariants
main_adcs_suite       % Phase 2: Full ADCS suite
main_advanced_adcs    % Phase 3: ST, USQUE, MPC, Simulink, C99 SIL, MC
main_orbital_gnc      % Phase 7: 6-DoF orbital & dual propulsion (10/10 PASS)
```

If you modified LaTeX files under `docs/`:

```bash
./docs/build_docs.sh  # Must finish with 0 errors, 0 warnings, and 0 Overfull hbox/vbox
```

---

## Pull Request Workflow

1. **Fork** the repository and create a descriptive feature branch from `main`:
   ```bash
   git checkout -b feat/your-feature-name
   # or: fix/issue-description, scenario/6u-lunar-gateway, docs/update-guide
   ```
2. Make focused, atomic commits using Conventional Commits (`feat:`, `fix:`, `docs:`, `test:`, `ci:`, `scenario:`).
3. Run the local verification suite above and confirm all checks pass.
4. Open a Pull Request against `main` using our [Pull Request Template](.github/PULL_REQUEST_TEMPLATE.md).
5. Ensure all GitHub Actions CI checks turn green; maintainers will review both code quality and physical/mathematical fidelity.

---

## Licensing of Contributions

By submitting a Pull Request, you agree that your software contributions are licensed under the **Apache License 2.0** ([LICENSE](LICENSE)) and documentation/figure contributions under **CC BY 4.0** ([LICENSE-DOCS](LICENSE-DOCS)).
