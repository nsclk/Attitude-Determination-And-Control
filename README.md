# 6-DoF CubeSat ADCS, Dual-Propulsion Orbital GNC & Live 3D WebGL Engineering Suite

<p align="center">
  🌐 <strong>English</strong> &nbsp;|&nbsp; <a href="README.tr.md"><strong>Türkçe (Turkish)</strong></a>
</p>

<p align="center">
  <a href="https://github.com/nsclk/Attitude-Determination-And-Control/actions/workflows/ci.yml"><img src="https://github.com/nsclk/Attitude-Determination-And-Control/actions/workflows/ci.yml/badge.svg" alt="Open-Source CI"/></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/Code%20License-Apache%202.0-2EA043?style=flat-square" alt="Apache 2.0 License"/></a>
  <a href="LICENSE-DOCS"><img src="https://img.shields.io/badge/Docs%20%26%20Paper-CC%20BY%204.0-1F6FEB?style=flat-square" alt="CC BY 4.0"/></a>
  <img src="https://img.shields.io/badge/MATLAB-R2022b%2B-0076A8?style=flat-square&logo=mathworks&logoColor=white" alt="MATLAB R2022b+"/>
  <img src="https://img.shields.io/badge/Three.js-60%20FPS%206--DoF%20WebGL-000000?style=flat-square&logo=threedotjs&logoColor=white" alt="Three.js 60 FPS WebGL"/>
  <img src="https://img.shields.io/badge/ANSI%20C99%20SIL-0%20mallocs%20%C2%B7%201.48%20%CE%BCs-2EA043?style=flat-square" alt="ANSI C99 SIL"/>
  <img src="https://img.shields.io/badge/6--DoF%20Orbital%20GNC-10%2F10%20PASS-1F6FEB?style=flat-square" alt="6-DoF Orbital GNC"/>
  <img src="https://img.shields.io/badge/Monte%20Carlo-100%2F100%20PASS-8957E5?style=flat-square" alt="100/100 Monte Carlo"/>
  <img src="https://img.shields.io/badge/IEEE%20TAES%20Paper-21%20pp%20%C2%B7%2037%20Refs-B31B1B?style=flat-square" alt="IEEE TAES Paper"/>
  <img src="https://img.shields.io/badge/Beamer%20Deck-24%20Slides%20(16%3A9)-D97706?style=flat-square" alt="24-Slide Deck"/>
</p>

<p align="center">
  <img src="results/orbital_figures/threejs_p1_5_replay_demo.gif" alt="Verified 5400s Problem 1–5 Three.js 60 FPS WebGL Simulation (MATLAB REPLAY)" width="100%" />
</p>

<p align="center">
  <em><strong>1. Core Problem 1–5 Simulation — Three.js 60 FPS WebGL (<code>MATLAB REPLAY · 0 → 5400 s</code>):</strong> Verified 5400 s (<code>54,000</code>-step) LEO attitude dynamics, 11.7° tilted dipole / IGRF-13 geomagnetic field, cylindrical Earth shadow (<code>SUNLIT → ECLIPSE</code>) transition, and 9-state MEKF online magnetometer bias calibration (<code>[3, 5, 6] μT</code>).</em><br/>
  <strong>▶ <a href="results/orbital_figures/threejs_p1_5_replay_demo.mp4">Watch / Download Problem 1–5 5400s HD MP4 (1280×800, H.264)</a></strong> ·
  📄 <a href="docs/paper/cubesat_adcs_ieee.pdf">Q1 IEEE TAES Paper (21 pp., PDF)</a> ·
  🎞️ <a href="docs/slides/cubesat_adcs_slides.pdf">24-Slide Beamer Deck (PDF)</a>
</p>

<p align="center">
  <img src="results/orbital_figures/threejs_6dof_demo.gif" alt="Live 60 FPS Three.js 6-DoF CubeSat Orbital, Dual-Propulsion & ANSI C99 SIL Simulator" width="100%" />
</p>

<p align="center">
  <em><strong>2. Live 6-DoF Propulsion &amp; Orbital GNC Cockpit — Three.js 60 FPS WebGL + Native ANSI C99 SIL (<code>LIVE SANDBOX</code>):</strong> Chemical Hohmann <code>+138 km</code> transfer burn (amber exhaust plume + real-time stretching 3D osculating ellipse) and Electric Ion <code>5 mN</code> spiral climb (cyan plasma plume).</em><br/>
  <strong>▶ <a href="results/orbital_figures/threejs_6dof_demo.mp4">Watch / Download Live 6-DoF Propulsion HD MP4 (1280×800, H.264)</a></strong>
</p>

---

This repository delivers an end-to-end, mathematically verified **6-DoF Attitude Determination, Control, and Orbital Guidance, Navigation & Control (GNC) Engineering Suite** for Low Earth Orbit (LEO) CubeSats (`1U / 3U / 6U`), progressing seamlessly from **five foundational dynamics & sensor problems (Problem 1–5)** to **fault-tolerant flight software, malloc-free ANSI C99 SIL, 100-run parallel Monte Carlo qualification, dual-propulsion Cowell 6-DoF orbital maneuvers, a live 60 FPS Three.js WebGL cockpit, and a publication-grade IEEE TAES manuscript**.

1. **Core Problem 1–5 Simulation (`main_simulation.m` / `src/`):** Solves 3–2–1 Euler rotational dynamics, passive scalar-first unit quaternions, Modified Rodrigues Parameters (MRPs), an analytical tilted geomagnetic dipole, and a 3-axis body-frame magnetometer over one full LEO orbit (`N = 54,000`, `Δt = 0.1 s`, `5400 s`), verified to machine precision (`≤ 1.27e-15`).
2. **Full ADCS Engineering Suite (`main_adcs_suite.m` / `adcs/`):** Adds real **IGRF-13** geomagnetic fields, cylindrical Earth umbra eclipses, Digital Sun Sensor, MEMS 3-axis gyroscope, four physical disturbance torques, single-frame **TRIAD/QUEST** estimators benchmarked against the exact two-vector Fisher CRLB, an online-calibrating **9-state MEKF**, $\chi^2$ NIS **Fault Detection & Isolation (FDI)** across three injected faults, and closed-loop **B-Dot + Reaction Wheel / Magnetorquer Nadir control**.
3. **Advanced ADCS, Simulink, ANSI C99 SIL & 100× Monte Carlo (`main_advanced_adcs.m` / `advanced_adcs/`, `simulink/`, `embedded/`):** Zenith Star Tracker (`26.2"` RMS), 19-sigma Crassidis–Markley **USQUE vs. MEKF** (`95°` lost-in-space stress test), constrained convex **QP-MPC** (`120°` agile slew, `0.00%` rate-limit violation), 5-subsystem 10 Hz **Simulink** flight model, zero-`malloc` **ANSI C99** flight code (`1757 LOC`, `1.48 μs/step`, `5.12e-13` SIL parity), and **`100/100`** parallel Monte Carlo qualification.
4. **Unified Parametric Scenario Engine (`load_scenario.m`, `run_scenario.m`, `scenarios/*.json`):** Single-source JSON mission schema (`schema_version: 1`) shared identically between MATLAB and Three.js to configure and benchmark `1U / 3U / 6U` buses, orbits, sensors, faults, and propulsion systems.
5. **Coupled 6-DoF Orbital Mechanics & Dual-Propulsion GNC (`main_orbital_gnc.m` / `orbital_gnc/`):** Full Cowell RK4 ECI propagator ($J_2/J_3/J_4$, co-rotating exponential drag, eclipse-gated SRP, variable-mass Tsiolkovsky & inertia scaling, `1.5 mm` CG-offset thruster torque), dual **Chemical (`0.50 N, 220 s`)** & **Electric Ion (`5 mN, 1500 s`)** propulsion, `< 2.0°` ADCS firing interlock, and four autonomous missions (**10/10 PASS**).
6. **Live 60 FPS Three.js 6-DoF WebGL + Native ANSI C99 SIL Cockpit (`visualization/web/`):** Real-time morphing 3D osculating orbits, custom GLSL Chemical/Ion exhaust plumes, live fault injection, 4-tab Scenario Builder with dynamic `1U/3U/6U` mesh morphing, and live C99 SIL verification (`5.55e-17` parity).

---

## Visual Walkthrough: From Problem 1–5 to Live 6-DoF Mission Control

### 1. Core Problem 1–5 Solutions (`main_simulation.m`)

All five foundational problems (`n = 6`, `512 km`, `83.0°`, `Δt = 0.1 s`, `54,000` steps) are unified in a single core and verified across every kinematic and magnetic invariant to machine precision (`≤ 1.27e-15`):

| Problem 1: 3–2–1 Euler Attitude Dynamics (`φ, θ, ψ` & `ω`) | Problem 2: Passive Unit Quaternions (`q₁..q₄` & `q̇`) |
| :---: | :---: |
| ![Problem 1 Euler Dynamics](results/figures/summary/summary_01_p1_attitude_dynamics.png) | ![Problem 2 Quaternions](results/figures/summary/summary_02_p2_quaternions.png) |
| **Problem 3: Modified Rodrigues Parameters (MRP `p₁..p₃`)** | **Problem 4: Tilted-Dipole Earth Magnetic Field (`H(t)` & `H_o(t)`)** |
| ![Problem 3 MRP](results/figures/summary/summary_03_p3_mrp.png) | ![Problem 4 Magnetic Field](results/figures/summary/summary_04_p4_magnetic_field.png) |

<p align="center">
  <strong>Problem 5: Body-Frame 3-Axis Magnetometer Measurement Model (<code>H_m(t) = A(t)·H_o(t) + b_m + η</code>)</strong><br/>
  <img src="results/figures/summary/summary_05_p5_magnetometer.png" alt="Problem 5 Magnetometer Model" width="76%" />
</p>

---

### 2. Live 60 FPS Three.js 6-DoF WebGL + Native ANSI C99 SIL Cockpit

| Chemical Hohmann Transfer (`0.50 N, 220 s` — Amber Exhaust Plume) | Electric Ion Spiral (`5.0 mN, 1500 s` — Cyan Plasma Plume) |
| :---: | :---: |
| ![WebGL Hohmann Burn](results/orbital_figures/webgl_01_hohmann_burn.png) | ![WebGL Ion Spiral](results/orbital_figures/webgl_02_ion_spiral.png) |
| `🔥 BURN ACTIVE` · `Align 0.0°/2.0°` · `Ap/Pe 622.1/512.0 km` · `ANSI C99 SIL 4.0 μs` (`\|JS−C99\| = 5.42e-20`) · Live stretching 3D osculating ellipse & dashed target ring | `⚡ ION BURN` · `Align 0.0°/2.0°` · `Δv Rem 4401 m/s` · `ANSI C99 SIL 6.0 μs` (`\|JS−C99\| = 2.78e-17`) · Expanding 3D flown spiral trail & live `Orbit Alt & Δv` telemetry |

---

### 3. Phase 2 — Space Environment, 9-State MEKF, Fault-Tolerant FDI & Active ADCS (`main_adcs_suite.m`)

| Space Environment: IGRF-13 vs. Tilted Dipole & Eclipse (`2141 s`) | Static Estimators (TRIAD/QUEST vs. Fisher CRLB) & MEKF |
| :---: | :---: |
| ![ADCS 01 Space Environment](results/adcs_figures/adcs_01_space_environment.png) | ![ADCS 02 Attitude Estimation](results/adcs_figures/adcs_02_attitude_estimation_comparison.png) |
| **9-State MEKF Online Gyroscope & Magnetometer Bias Calibration** | **$\chi^2$ NIS FDI Across 3 Injected Faults (`58.7×` Error Reduction)** |
| ![ADCS 03 MEKF Calibration](results/adcs_figures/adcs_03_mekf_online_calibration.png) | ![ADCS 04 FDI Fault Tolerant](results/adcs_figures/adcs_04_fdi_fault_tolerant.png) |
| **Closed-Loop Active Control (B-Dot + RW/MTQ Nadir `0.0029°`)** | **MATLAB 3D Mission Control Animation ([MP4](results/adcs_figures/adcs_3d_mission.mp4))** |
| ![ADCS 05 Active Control](results/adcs_figures/adcs_05_active_control.png) | ![MATLAB 3D Mission Animation](results/adcs_figures/adcs_3d_hero.gif) |

---

### 4. Phase 3 — Star Tracker, USQUE vs. MEKF, QP-MPC, Simulink/C99 SIL & 100× Monte Carlo (`main_advanced_adcs.m`)

| Zenith (`-Z_B`) Star Tracker & KOZ Fusion (`26.2"` RMS) | `95°` Lost-in-Space Stress Test: USQUE vs. MEKF (`5.5×` Faster) |
| :---: | :---: |
| ![Adv 01 Star Tracker](results/advanced_figures/adv_01_star_tracker_fusion.png) | ![Adv 02 USQUE vs MEKF](results/advanced_figures/adv_02_ukf_vs_mekf.png) |
| **Agile `120°` Slew: Constrained QP-MPC vs. LQR vs. PD (`0.00%` Viol.)** | **5-Subsystem Closed-Loop Simulink Flight Model (`10 Hz`)** |
| ![Adv 03 MPC LQR PD](results/advanced_figures/adv_03_mpc_lqr_pd_slew.png) | ![Adv 04a Simulink Diagram](results/advanced_figures/adv_04a_simulink_diagram.png) |
| **Malloc-Free ANSI C99 SIL Parity (`5.12e-13`, `1.48 μs/step`)** | **100-Run Parallel (`parfor`) Monte Carlo Qualification (`100/100`)** |
| ![Adv 04 Simulink & SIL](results/advanced_figures/adv_04_simulink_and_sil.png) | ![Adv 05 Monte Carlo 100](results/advanced_figures/adv_05_monte_carlo_100.png) |

---

### 5. Phase 6 — Unified Parametric Scenario Engine (`1U / 3U / 6U` Cross-Mission Benchmark)

<p align="center">
  <img src="results/scenarios/scenario_comparison.png" alt="Multi-Bus Parametric Scenario Comparison" width="88%" /><br/>
  <em>Automated 2×2 engineering benchmark across <code>1U LEO 512 km</code>, <code>3U SSO 600 km</code>, and <code>1U ISS 408 km (~10× drag)</code> driven by the shared <code>scenarios/*.json</code> schema.</em>
</p>

---

### 6. Phase 7 — Coupled 6-DoF Orbital Mechanics, Dual Propulsion & Autonomous GNC (`main_orbital_gnc.m`, `10/10 PASS`)

| M1: Chemical Hohmann (`512 → 650 km`, `0.0000%` Tsiolkovsky Error) | M2: Controlled Retrograde Deorbit & Re-Entry (`< 120 km`) |
| :---: | :---: |
| ![Orb 01 Hohmann](results/orbital_figures/orb_01_hohmann_transfer.png) | ![Orb 02 Deorbit](results/orbital_figures/orb_02_deorbit_reentry.png) |
| **M3: Plane Change (`+1°`) & 3U SSO $J_2$ Precession (`0.23%` Error)** | **M4: Ion Spiral (`0.09%` Edelbaum) & ISS `408 km` Station-Keeping** |
| ![Orb 03 Plane Change & SSO](results/orbital_figures/orb_03_plane_change_j2_sso.png) | ![Orb 04 Ion Spiral & ISS SK](results/orbital_figures/orb_04_electric_spiral_drag.png) |

<p align="center">
  <strong>6-DoF Thruster CG-Offset (<code>1.5 mm</code> → <code>0.901 mN·m</code>) &amp; Reaction Wheel Momentum Coupling (Peak <code>3.56 / 15.0 mN·m·s = 23.7%</code>, Zero Saturation)</strong><br/>
  <img src="results/orbital_figures/orb_05_6dof_coupling_summary.png" alt="Orb 05 6-DoF Coupling Summary" width="82%" />
</p>

---

### 7. Standalone Flight-Hardware 3D CubeSat Models (`1U / 3U / 6U` — `.glb` & `.stl`)

All three spacecraft classes share a single procedural PBR geometry module ([spacecraft_models.js](visualization/web/spacecraft_models.js)) between the live 60 FPS Three.js cockpit and standalone 3D exports ([export_3d_models.mjs](scripts/export_3d_models.mjs)) in **glTF 2.0 binary (`.glb`, true metric meters)** and **CAD/3D-print binary `.stl` (1:1 millimeters — interactive 3D preview natively supported on GitHub)**:

<p align="center">
  <img src="models/cubesat_models_showcase.png" alt="Flight-Hardware 1U, 3U, and 6U CubeSat 3D Models Showcase" width="100%" />
</p>

| CubeSat Bus | Physical Envelope | Sub-Parts / Triangles | Baked-PBR glTF 2.0 (`.glb`) | Interactive CAD / 3D Print (`.stl`) |
| :--- | :---: | :---: | :---: | :---: |
| **1U Polar LEO Bus** | `10 × 10 × 10 cm` | `352` parts · `21,064` tris | [cubesat_1u.glb](models/cubesat_1u.glb) (`1.0 MB`) | [cubesat_1u.stl](models/cubesat_1u.stl) (`1.0 MB`) |
| **3U Sun-Synchronous EO Bus** | `10 × 10 × 30 cm` | `470` parts · `23,292` tris | [cubesat_3u.glb](models/cubesat_3u.glb) (`1.1 MB`) | [cubesat_3u.stl](models/cubesat_3u.stl) (`1.1 MB`) |
| **6U Wide Multi-Payload Bus** | `20 × 10 × 30 cm` | `713` parts · `34,862` tris | [cubesat_6u.glb](models/cubesat_6u.glb) (`1.4 MB`) | [cubesat_6u.stl](models/cubesat_6u.stl) (`1.7 MB`) |

*(Includes baked crinkled Kapton MLI normal maps, brushed CNC aluminum, chamfered GaAs solar cells, ISISpace-style UHF ribbon module, pocketed GPS/S-Band patches, and internal PC/104 + non-intersecting RW/MTQ stack inspectable live via **Scene Layers → Cutaway (Internal ADCS)**. Regenerate anytime via `node scripts/export_3d_models.mjs`.)*

<details>
<summary><strong>📸 6-Angle Engineering Inspection Sheets (1U · 3U · 6U — All Faces + Internal Cutaway)</strong></summary>

Each sheet is rendered directly from the baked-PBR `.glb` export (plus the live internal cutaway) across 6 views: **ISO 3/4 Hero**, **`+X_B` Ram**, **`-X_B` Aft Propulsion**, **`+Z_B` Nadir Optics**, **`-Z_B` Zenith Deck**, and **Internal ADCS Cutaway**.

#### 1U Polar LEO Bus (`10 × 10 × 10 cm`)
![1U CubeSat 6-Angle Engineering Inspection](models/gallery_1u_all_angles.png)

#### 3U Sun-Synchronous EO Bus (`10 × 10 × 30 cm`)
![3U CubeSat 6-Angle Engineering Inspection](models/gallery_3u_all_angles.png)

#### 6U Wide Multi-Payload Bus (`20 × 10 × 30 cm`)
![6U CubeSat 6-Angle Engineering Inspection](models/gallery_6u_all_angles.png)

</details>

---

## Repository Structure

```text
Attitude-Determination-And-Control/
├── main_simulation.m                  # Core Problem 1–5 runner (invariant verification + 40 figures)
├── main_adcs_suite.m                  # Full ADCS Engineering Suite runner (7-stage pipeline)
├── main_advanced_adcs.m               # Phase 3 Advanced ADCS Suite (ST, USQUE, MPC, Simulink, C99 SIL, 100× MC)
├── launch_3d_simulator.m              # Standalone MATLAB 3D Mission Control quick launcher (~3 s)
├── load_scenario.m                    # Phase 6/7 JSON scenario loader & physical derivation (r0, ω0, ρ_atm, KOZ, propulsion)
├── run_scenario.m                     # Phase 6 parametric P1–5 + ADCS runner (isolated results/scenarios/<id>/)
├── compare_scenarios.m                # Phase 6 multi-scenario benchmark table & 2×2 publication figure
├── main_orbital_gnc.m                 # Phase 7 6-DoF Orbital Mechanics, Dual Propulsion & 4 Autonomous Missions runner
├── README.md                          # Primary English documentation, visual walkthrough & verified scorecards
├── README.tr.md                       # Complete Turkish documentation (Türkçe sürüm)
├── orbital_gnc/                       # Phase 7 Coupled 6-DoF Cowell ECI Orbital & Propulsion GNC Modules
│   ├── orb_config.m                   # Zonal harmonics (J2/J3/J4), dual propulsion (Chem/Ion) & mission definitions
│   ├── orb_propagator_6dof.m          # 6-DoF Cowell RK4 (J2/J3/J4, co-rotating drag, SRP, Tsiolkovsky, J(m), RW/MTQ)
│   ├── orb_missions.m                 # 4 autonomous missions (Hohmann, Deorbit, Plane Change + SSO J2, Ion Spiral + ISS SK)
│   └── orb_verify_and_plot.m          # 10-criterion quantitative scorecard & 5× 200 DPI publication figures
├── scenarios/                         # Phase 6/7 Unified Schema v1 Parametric Mission Presets (MATLAB ↔ Web, +propulsion)
│   ├── default_1u_leo_512km.json      # 1U LEO Nominal (512 km, 83.0° — verified baseline)
│   ├── 3u_sso_earth_obs.json          # 3U Sun-Synchronous Earth Observation (600 km, 97.8° SSO)
│   ├── iss_400km_high_drag.json       # 1U ISS High-Drag Deployment (408 km, 51.6°, 12°/s tumble, ~10× drag)
│   └── fault_storm_stress.json        # 1U Severe Fault & Disturbance Storm (10× dipole, 2× gyro bias, 35 μT)
├── src/                               # Unified Core Problem 1–5 Modules
│   ├── config_params.m                # Central mission parameters (default n = 6)
│   ├── sim_p1_attitude_dynamics.m     # Problem 1: Euler angles (phi, theta, psi), angular rates & DCM A(k)
│   ├── sim_p2_quaternions.m           # Problem 2: Passive unit quaternions (q1..q4) & derivatives (q1_dot..q4_dot)
│   ├── sim_p3_mrp.m                   # Problem 3: Modified Rodrigues Parameters (p1, p2, p3)
│   ├── sim_p4_magnetic_field.m        # Problem 4: Tilted-dipole Earth magnetic field H(t) & H_o(t)
│   ├── sim_p5_magnetometer.m          # Problem 5: Body-frame 3-axis magnetometer measurement model
│   ├── verify_simulation.m            # Problem 1–5 mathematical & physical invariant verification
│   └── plot_all_results.m             # 35 individual PNG + 5 summary MATLAB figure generator
├── adcs/                              # Full 1U CubeSat ADCS Engineering Suite
│   ├── adcs_config.m                  # Space environment, sensor, MEKF, FDI & active control settings
│   ├── adcs_space_environment.m       # IGRF-13, cylindrical umbra, Digital Sun Sensor, MEMS gyro, 4 disturbances
│   ├── adcs_static_estimators.m       # Single-frame attitude determination: TRIAD (raw/calibrated) & QUEST (Davenport)
│   ├── adcs_mekf_estimator.m          # 9-state MEKF (attitude + gyro bias + online magnetometer bias)
│   ├── adcs_fdi_fault_tolerant.m      # 3 magnetometer faults, NIS/sliding-window FDI & fault-tolerant MEKF
│   ├── adcs_active_control.m          # Closed-loop RK4: Phase A B-Dot detumbling + Phase B RW/MTQ Nadir pointing
│   ├── adcs_verify_suite.m            # Automated quantitative ADCS scorecard (PASS/FAIL)
│   ├── adcs_plot_suite.m              # 5× 200 DPI engineering figure generator
│   ├── adcs_animate_3d.m              # MATLAB Interactive 3D Mission Control Simulator (MP4 + GIF + 2× PNG)
│   └── export_3d_telemetry.m          # Verified telemetry JSON + 2K Earth texture exporter
├── advanced_adcs/                     # Phase 3 Advanced ADCS Engineering Modules
│   ├── adv_config.m                   # Star Tracker, USQUE, MPC/LQR, Simulink, SIL & Monte Carlo settings
│   ├── adv_star_tracker.m             # -Z_B Zenith Star Tracker (Sun / Earth-limb / angular-rate KOZ blinding)
│   ├── fsw_adcs_step.m                # Pure-functional, malloc-free, %#codegen single-source flight core
│   ├── adv_ukf_vs_mekf.m              # Crassidis–Markley USQUE (UKF) vs. 9-state MEKF (Nominal & 95° Stress)
│   ├── adv_mpc_lqr_pd.m               # 120° agile slew: Constrained QP-MPC vs. LQR vs. Quaternion PD
│   ├── adv_monte_carlo.m              # 100-run parallel (parfor) closed-loop Monte Carlo qualification
│   ├── adv_verify_all.m               # Phase 3 automated quantitative scorecard (PASS/FAIL)
│   └── adv_plot_suite.m               # 5× 200 DPI Phase 3 engineering figure generator
├── simulink/                          # Programmatic Closed-Loop Simulink Flight Model
│   ├── build_adcs_simulink.m          # 5-subsystem Simulink model builder, saver & runner
│   └── adcs_flight_sim.slx            # Saved 10 Hz closed-loop Simulink flight model
├── embedded/                          # Embedded ANSI C99 Codegen, SIL Verification & Live SIL Daemon
│   ├── run_codegen_and_sil.m          # MATLAB/Embedded Coder ANSI C99 codegen, static audit & 2000-step SIL
│   ├── sil_harness.c                  # Native C99 (CLOCK_MONOTONIC) SIL benchmark harness
│   ├── fsw_sil_daemon.c               # 0-malloc persistent stdin/stdout ANSI C99 live SIL bridge daemon
│   └── codegen/                       # Generated standalone, 0-malloc ANSI C99 flight software (14 files, 1757 LOC)
├── visualization/                     # Three.js 60 FPS WebGL 3D Visualization & Live SIL Pipeline
│   ├── data/                          # MATLAB-exported shared 3D telemetry & 2K Earth textures
│   │   ├── mission_telemetry.json     # 541 frames (10 s stride, 0–5400 s) across all 3 replay modes
│   │   ├── earth_texture.png          # 2048×1024 equirectangular satellite albedo + bathymetry + polar ice
│   │   └── earth_spec.png             # 2048×1024 ocean specular reflection mask
│   └── web/                           # Three.js / WebGL 60 FPS Live Physics + ANSI C99 SIL & Mission Control
│       ├── package.json               # Local (offline) Three.js dependency specification
│       ├── server.mjs                 # Zero-dependency Node.js HTTP server + C99 SIL & /api/scenarios bridge
│       ├── live_physics.js            # Pure browser ES module: 6-DoF Cowell RK4 (J2–J4/Drag/SRP), dual propulsion, MEKF+FDI & SIL
│       ├── launch_web_sim.sh          # One-command quick launcher (chmod +x)
│       ├── index.html                 # Unified Mission Control HUD + Propulsion Cockpit + 4-Tab Scenario Builder
│       ├── style.css                  # NASA/SpaceX glassmorphic dark-space cockpit theme
│       ├── spacecraft_models.js       # Shared flight-hardware 1U/3U/6U PBR 3D geometry builder
│       └── app.js                     # 60 FPS WebGL engine, 1U/3U/6U mesh morphing, GLSL plumes & morphing orbits
├── models/                            # Standalone downloadable 1U/3U/6U 3D models (baked-PBR .glb + 1:1 CAD/3D-print .stl)
│   ├── cubesat_1u.glb / .stl          # 1U Polar LEO CubeSat (352 parts, 21,064 tris)
│   ├── cubesat_3u.glb / .stl          # 3U SSO Earth-Observation CubeSat (470 parts, 23,292 tris)
│   ├── cubesat_6u.glb / .stl          # 6U Twin-Optics Multi-Payload CubeSat (713 parts, 34,862 tris)
│   ├── cubesat_models_showcase.png    # Studio PBR 4-panel showcase (1U, 1U Cutaway, 3U, 6U)
│   └── gallery_{1u,3u,6u}_all_angles.png  # High-DPI 6-angle engineering inspection sheets (all faces + cutaway)
├── docs/                              # Phase 5/8 Q1 IEEE TAES Paper & 16:9 Beamer Defense Deck (LaTeX)
│   ├── build_docs.sh                  # One-command reproducible LaTeX builder (chmod +x, --all|--paper|--slides)
│   ├── references.bib                 # 37 peer-reviewed aerospace, ADCS, propulsion & astrodynamics BibTeX refs
│   ├── paper/                         # Q1 IEEE Transactions (2-column, IEEEtran) manuscript
│   │   ├── cubesat_adcs_ieee.tex      # 11 sections, 6 formal propositions/proofs, 3 algorithms, 20 figures, 8 tables
│   │   └── cubesat_adcs_ieee.pdf      # Compiled 21-page IEEE manuscript (Letter, 11.0 MiB, 0 errors/overfulls)
│   └── slides/                        # Hybrid Dark/Light Aerospace 16:9 Conference Presentation (Beamer)
│       ├── cubesat_adcs_slides.tex    # 24-slide 16:9 Beamer source (3 dark showcase + 21 crisp technical slides)
│       └── cubesat_adcs_slides.pdf    # Compiled 24-slide 16:9 presentation PDF (10.3 MiB, 0 errors/warnings)
└── results/
    ├── figures/                       # Problem 1–5 figures (p1..p5 + summary/summary_01_p1..05_p5.png)
    ├── adcs_figures/                  # ADCS Suite figures, 3D animations & hero GIF/MP4
    │   ├── adcs_01_space_environment.png
    │   ├── adcs_02_attitude_estimation_comparison.png
    │   ├── adcs_03_mekf_online_calibration.png
    │   ├── adcs_04_fdi_fault_tolerant.png
    │   ├── adcs_05_active_control.png
    │   ├── adcs_06_3d_snapshot.png
    │   ├── adcs_07_3d_control_eclipse.png
    │   ├── adcs_3d_hero.gif
    │   ├── adcs_3d_animation.gif
    │   └── adcs_3d_mission.mp4
    ├── advanced_figures/              # Phase 3 Advanced ADCS 200 DPI figures & Simulink architecture diagram
    │   ├── adv_01_star_tracker_fusion.png
    │   ├── adv_02_ukf_vs_mekf.png
    │   ├── adv_03_mpc_lqr_pd_slew.png
    │   ├── adv_04a_simulink_diagram.png
    │   ├── adv_04_simulink_and_sil.png
    │   └── adv_05_monte_carlo_100.png
    ├── scenarios/                     # Phase 6 isolated scenario outputs & 2×2 comparison figure
    │   └── scenario_comparison.png
    └── orbital_figures/               # Phase 7 6-DoF Orbital GNC figures, 2K WebGL captures & demo videos
        ├── orb_01_hohmann_transfer.png
        ├── orb_02_deorbit_reentry.png
        ├── orb_03_plane_change_j2_sso.png
        ├── orb_04_electric_spiral_drag.png
        ├── orb_05_6dof_coupling_summary.png
        ├── webgl_01_hohmann_burn.png
        ├── webgl_02_ion_spiral.png
        ├── threejs_p1_5_replay_demo.gif
        ├── threejs_p1_5_replay_demo.mp4
        ├── threejs_6dof_demo.gif
        └── threejs_6dof_demo.mp4
```

*(Large regenerated `.mat` datasets, `slprj/` caches, `node_modules/`, and platform-specific compiled C99 binaries are excluded via `.gitignore` and reproduced automatically by the commands below.)*

---

## Quick Start

### MATLAB Simulation & Verification Pipelines

Run inside MATLAB (R2022b+ with Aerospace Toolbox for `igrfmagm` and Statistics and Machine Learning Toolbox for `chi2inv`):

```matlab
% 1) Core Problem 1–5 simulation, invariant checks & 40 figures:
main_simulation

% 2) Full 1U CubeSat ADCS Engineering Suite (auto-loads or runs Problem 1–5):
main_adcs_suite

% 3) Launch interactive MATLAB 3D Mission Control Simulator directly (~3 s):
launch_3d_simulator

% 4) Export verified telemetry JSON + 2K Earth textures for the Three.js WebGL simulator:
addpath('adcs'); export_3d_telemetry

% 5) Phase 3 Advanced ADCS Suite (Star Tracker, USQUE, QP-MPC, Simulink, ANSI C99 SIL, 100× MC):
main_advanced_adcs

% 6) Phase 6 Unified Parametric Scenario Engine (run any scenarios/<id>.json):
res_3u = run_scenario('3u_sso_earth_obs');
cmp    = compare_scenarios({'default_1u_leo_512km', '3u_sso_earth_obs', 'iss_400km_high_drag'});

% 7) Phase 7 Coupled 6-DoF Orbital Mechanics, Dual Propulsion & 4 Autonomous Missions (10/10 PASS):
main_orbital_gnc
```

### Interactive 60 FPS Three.js WebGL + Native ANSI C99 SIL Simulator (Browser)

Runs 100% locally with zero external CDNs:

```bash
# 1) Install the local Three.js package once after cloning:
cd visualization/web && npm install && cd ../..

# 2) (Optional) Compile the native 0-malloc ANSI C99 live SIL bridge daemon (no MATLAB required):
cc -O2 -std=c99 -Iembedded/codegen -Iembedded/portable_include \
  embedded/fsw_sil_daemon.c embedded/codegen/fsw_adcs_step.c \
  embedded/codegen/fsw_adcs_step_data.c embedded/codegen/fsw_adcs_step_initialize.c \
  embedded/codegen/fsw_adcs_step_terminate.c embedded/codegen/mldivide.c \
  embedded/codegen/mrdivide_helper.c -lm -o embedded/fsw_sil_daemon

# 3) Launch the local Node.js server & open http://localhost:8765/web/index.html:
./visualization/web/launch_web_sim.sh
# or directly:
node visualization/web/server.mjs
```

### Q1 IEEE TAES Paper & 24-Slide Beamer Presentation (LaTeX)

```bash
# Build both the 21-page IEEE TAES paper and the 24-slide 16:9 Beamer presentation:
./docs/build_docs.sh

# Or build individually:
./docs/build_docs.sh --paper
./docs/build_docs.sh --slides
```

To run with a different parametric profile index `n`, edit `n_student` in `main_simulation.m` and run `main_simulation` followed by `main_adcs_suite`:

```matlab
n_student = 6; % Default most-stable trajectory (selected from n = 1..15 sweep)
```

---

## Parametric Profile Selection (`n = 6`)

A systematic sweep across `n = 1..15` selects **`n = 6`** as the nominal baseline:

* **Gimbal-Lock Margin:** $\max|\theta| = 55.59^\circ$ ($\min|\cos\theta| = 0.5650$) — maximum margin from the $\pm 90^\circ$ pitch singularity across all candidate indices.
* **Continuous MRP Trajectory:** $\min(1 + q_1) = 0.5560 > 0.5$ — smooth, singularity-free MRP evolution with zero shadow-set switches required.
* **Orbital Consistency:** $i = 83.0^\circ$, altitude $h = 512\text{ km}$ ($r_0 = 6890.14\text{ km}$), Keplerian mean motion $\omega_0 = 0.001104\text{ rad/s}$ (matching the Problem 1 nominal $\omega_{\text{orbit}} = 0.0011\text{ rad/s}$ within `0.36%`).

---

## Mathematical Consistency & Convention Unification (Problems 1–5)

To guarantee machine-precision equivalence across all five foundational problem modules, the following subtle convention/typographical discrepancies in the source problem statements were resolved and proven:

1. **Problem 1 (Attitude Dynamics):**
   * Principal moments of inertia $J_x = 2.1\times 10^{-3},\; J_y = 2.0\times 10^{-3},\; J_z = 1.9\times 10^{-3}$ carry physical units of $\text{kg}\cdot\text{m}^2$.
   * A `cos_theta_min = 1e-6` pitch-singularity guard protects general `n` sweeps (`0` activations for `n = 6`).
2. **Problem 2 (Passive Scalar-First Quaternions):**
   * The 3–2–1 ($Z$–$Y$–$X$) Euler-to-quaternion conversion uses $q_4 = \cos\frac{\phi}{2}\cos\frac{\theta}{2}\sin\frac{\psi}{2} - \sin\frac{\phi}{2}\sin\frac{\theta}{2}\cos\frac{\psi}{2}$ (correcting the sign defect that otherwise induces a $\frac{1}{2}\sin\phi\sin\theta\sin\psi$ norm violation), ensuring $\|q\| = 1$ and $A(q) \equiv A(\phi,\theta,\psi)$ to machine precision.
   * Quaternion derivatives ($\dot{q}$) use the body-to-orbit relative angular rate $\boldsymbol{\omega}_{b/o} = [\omega_x,\; \omega_y + \omega_o\cos\phi,\; \omega_z - \omega_o\sin\phi]^T$, ensuring $\dot{q}(t) \equiv dq/dt$.
3. **Problem 3 (Modified Rodrigues Parameters):**
   * Matched to the scalar-first convention of Problem 2 ($q_1 = q_s$) via $p_1 = q_2/(1+q_1),\; p_2 = q_3/(1+q_1),\; p_3 = q_4/(1+q_1)$ so $A_{\text{MRP}}(\mathbf{p}) \equiv A_{\text{Euler}}(\phi,\theta,\psi)$ to `1.27e-15`, with an automatic shadow-set guard at $1+q_1 < 10^{-6}$ (`0` triggers for `n = 6`).
4. **Problem 4 (Tilted Geomagnetic Dipole):**
   * The second term of $H_3(t)$ is corrected to $+\cos(\omega_0 t)\sin(\varepsilon)\sin(\omega_e t)$, restoring the exact physical tilted-dipole axis invariant $(H_1/B_0)^2 + (H_2/B_0)^2 + (H_3/(2B_0))^2 \equiv 1$ to `8.882e-16`.

---

## Full 1U CubeSat ADCS Engineering Suite Architecture (`adcs/`)

1. **Space Environment & Multi-Sensor Suite (`adcs_space_environment.m`):** Circular LEO ECI/ECEF/geodetic kinematics, real **IGRF-13 (2024.5)** geomagnetic field evaluated on a 10 s grid with cubic-spline interpolation to 0.1 s (benchmarked directly against Problem 4's tilted dipole), cylindrical Earth umbra eclipse (`2141.0 s`), $\sigma = 0.5^\circ$ Digital Sun Sensor (`NaN` in eclipse), drifting-bias MEMS 3-axis gyroscope, and four physical disturbance torques (gravity gradient, aerodynamic drag, eclipse-gated SRP, and residual magnetic dipole).
2. **Static Attitude Determination (`adcs_static_estimators.m`):** Uncalibrated and bias-corrected **TRIAD** alongside full $4\times 4$ Davenport $K$-matrix eigenvector **QUEST**, analytically benchmarked against the exact two-vector Fisher Cramér–Rao Lower Bound (`5.578°`, exposing the $11.20^\circ$ Sun–magnetic-field GDOP pinch near $t \approx 5308\text{ s}$).
3. **9-State Multiplicative Extended Kalman Filter (`adcs_mekf_estimator.m`):** Error state $\delta\mathbf{x} = [\delta\boldsymbol{\theta};\; \delta\mathbf{b}_g;\; \delta\mathbf{b}_m]^T$ initialized from a `26.9°` attitude error and zero bias estimates (`[0,0,0]`), calibrating both MEMS gyro bias and `[3, 5, 6] μT` magnetometer hard-iron bias online with Joseph-form covariance updates through both the **35.7-minute eclipse** and the Sun–**B** GDOP corridor (`0.422°` sunlit / `0.773°` eclipse RMS).
4. **Statistical Fault Detection, Isolation & Fault-Tolerant MEKF (`adcs_fdi_fault_tolerant.m`):** Isolates three injected magnetometer faults — **F1** (`1200–1600 s`, X-axis `+25 μT` bias step), **F2** (`2400–2800 s`, eclipse-embedded frozen Y-axis), and **F3** (`4200–4600 s`, Z-axis `σ = 25 μT` noise burst) — using 3-DoF $\chi^2$ NIS, per-axis normalized innovations, 2 s sliding-window variance, and raw stuck-channel detection, inflating faulty-axis covariance ($R_{\text{eff}} = 10^6 R_m$) for a **`58.7×` fault-window RMS error reduction** (`28.189° → 0.480°`).
5. **Closed-Loop Active ADCS Control (`adcs_active_control.m`):** Full RK4 (`dt = 0.1 s`) coupled rigid-body + 3-axis Reaction Wheel (RW) + Magnetorquer (MTQ) dynamics under live disturbances: **Phase A (`0–2200 s`)** Lyapunov-passive critically damped Avanzini–Giulietti **B-Dot detumbling** (`6.406°/s → 0.105°/s`), followed by **Phase B (`2200–5400 s`)** quaternion PD + gyroscopic decoupling RW Nadir pointing (`36.5 s` settling, `0.0029°` steady-state RMS) with continuous MTQ momentum unloading (`|h_rw| <= 0.081 mN·m·s`).
6. **Visualization & MATLAB 3D Mission Control (`adcs_plot_suite.m`, `adcs_animate_3d.m`, `launch_3d_simulator.m`):** Generates 5× 200 DPI engineering figures, interactive dual-pane MATLAB 3D simulator (Orbit Frame detailed 1U CubeSat + rotating ECI textured Earth with `11.7°` dipole field lines and cylindrical umbra), HD video (`adcs_3d_mission.mp4`), `adcs_3d_hero.gif`, and 200 DPI snapshots (`adcs_06..07.png`).

---

## Verification Scorecards (`n = 6`, MATLAB R2022b, `checkcode`: 0 Warnings)

### Table A. Core Problem 1–5 Mathematical & Physical Invariants (`verify_simulation.m`)

| Module | Verified Metric | Measured Value | Status |
| :--- | :--- | :--- | :---: |
| **P1** | $\max\|A^T A - I\|_F$ (DCM orthogonality) | `6.453e-16` | PASS |
| **P1** | $\max|\det(A) - 1|$ (right-handed rotation) | `4.441e-16` | PASS |
| **P1** | $\max|\theta|$ / singularity guard triggers | `55.59°` / `0` triggers | PASS |
| **P2** | $\max|\|q\| - 1|$ (unit quaternion norm) | `3.331e-16` | PASS |
| **P2** | $\max|q \cdot \dot{q}|$ (orthogonality) | `2.575e-19` | PASS |
| **P2** | $\max\|A_{\text{Euler}} - A_q\|_F$ | `9.830e-16` | PASS |
| **P2** | $\max\|dq/dt - \dot{q}\|$ (kinematic consistency) | `1.132e-07` | PASS |
| **P3** | $\max\|A_{\text{Euler}} - A_{\text{MRP}}\|_F$ | `1.273e-15` | PASS |
| **P4** | Tilted-dipole axis invariant error | `8.882e-16` | PASS |
| **P4** | $\max|\|H_o\| - 1|$ (unit direction cosines) | `3.331e-16` | PASS |
| **P4** | Geomagnetic field magnitude $\|H\|$ range | `24.28 – 46.77 μT` | PASS |
| **P5** | Ideal body-frame norm preservation (DC / $\mu\text{T}$) | `4.441e-16` / `2.132e-14` | PASS |
| **P5** | Sample bias (DC, target `[0.04, 0.06, 0.08]`) | `[0.0400, 0.0600, 0.0800]` | PASS |
| **P5** | Sample $\sigma$ (DC, target `0.008`) | `[0.00802, 0.00801, 0.00800]` | PASS |
| **P5** | Sample bias ($\mu\text{T}$, target `[3, 5, 6]`) | `[2.999, 4.994, 6.008]` | PASS |
| **P5** | Sample $\sigma$ ($\mu\text{T}$, target `1.66`) | `[1.659, 1.655, 1.661]` | PASS |

### Table B. Full ADCS Engineering Suite Verification (`adcs_verify_suite.m`)

| Module | Verified Metric | Requirement | Measured Value | Status |
| :--- | :--- | :--- | :--- | :---: |
| **Environment** | Earth umbra eclipse duration | `500 – 3000 s` | `2141.0 s` (`39.6%` of orbit) | PASS |
| **Environment** | IGRF-13 $\|B\|$ range & dipole discrepancy | Finite, `20 – 60 μT` | `20.20 – 47.78 μT` (RMSE `6.13 μT`, mean angle `9.32°`) | PASS |
| **Environment** | Peak disturbance torques (Total / GG / Aero / SRP / Res) | Finite | `7.44e-9` (`3.63e-10` / `3.56e-9` / `6.88e-10` / `4.58e-9`) N·m | PASS |
| **Static** | Raw biased TRIAD RMS | Baseline reference | `17.888°` (sunlit) | — |
| **Static** | All sunlit RMS (Fisher CRLB = `5.578°`, $\min\alpha=11.20^\circ$) | `QUEST < TRIAD` | TRIAD `5.667°`, QUEST `5.666°` | PASS |
| **Static** | Well-conditioned sunlit RMS ($\alpha \ge 20^\circ$, `93.7%`) | `< 5.0°` & `Q < T` | TRIAD `4.340°`, QUEST `4.339°` | PASS |
| **Static** | Sunlit median error & eclipse `NaN` mask | `< 5.0°` & `NaN` | TRIAD `2.510°`, QUEST `2.507°` (Eclipse: `100% NaN`) | PASS |
| **9-State MEKF** | Steady-state 3D RMS (`t >= 600 s`, sunlit) | `< 1.0°` | `0.604°` (sunlit: `0.422°`) | PASS |
| **9-State MEKF** | Eclipse 3D RMS | `< 2.0°` | `0.773°` | PASS |
| **9-State MEKF** | Online magnetometer bias $\hat{\mathbf{b}}_m$ (true `[3, 5, 6] μT`) | Max err `< 0.5 μT` | `[3.005, 5.002, 5.977] μT` (max err `0.023 μT`) | PASS |
| **9-State MEKF** | Online gyroscope bias max error | `< 1.0e-4 rad/s` | `6.90e-06 rad/s` | PASS |
| **9-State MEKF** | Quaternion unit-norm error | `< 1.0e-10` | `4.44e-16` | PASS |
| **FDI-MEKF** | Detection delays (F1 / F2 / F3) | Each `< 10.0 s` | `[0.00, 0.90, 0.10] s` | PASS |
| **FDI-MEKF** | TPR / FPR / Isolation accuracy | `> 85%` / `< 5%` | `99.92%` / `0.34%` / `99.92%` | PASS |
| **FDI-MEKF** | Fault-window 3D RMS (Unprotected → FDI-MEKF) | `< 0.5×` & `< 2.5°` | `28.189°` → `0.480°` (**`58.7×`** gain; peak `46.58°` → `1.86°`) | PASS |
| **Active Control** | Phase A B-Dot detumbling (`0–2200 s`) | `> 6°/s` → `< 0.5°/s` | `6.406°/s` → `0.105°/s` | PASS |
| **Active Control** | Phase B Nadir pointing (`t >= 3000 s` RMS & settling) | `< 0.5°` | `0.0029°` (`1°` settling: `36.5 s`) | PASS |
| **Active Control** | Actuator bounds ($\max|h_{\text{rw}}|$, $\max|m_{\text{mtq}}|$, $\max|T_{\text{rw}}|$) | `<= 15 mNms`, `<= 0.20 Am²`, `<= 1.0 mNm` | `0.081 mN·m·s` / `0.0150 A·m²` / `0.0641 mN·m` | PASS |

### Table C. 3D Visualization & Shared Telemetry Pipeline QA

| Component | Verified Output / Metric | Measured Value | Status |
| :--- | :--- | :--- | :---: |
| **Telemetry & Textures** | `mission_telemetry.json` (`adcs/export_3d_telemetry.m`) | `578.1 KB`, `541` frames (`0–5400 s`), 3 modes, `0 NaN`, `checkcode: 0` | PASS |
| **Telemetry & Textures** | `earth_texture.png` & `earth_spec.png` | `2048×1024` (`1.09 MiB` / `23.0 KB`), verified geodetic orientation | PASS |
| **Three.js WebGL** | Live Chrome/Playwright QA (`http://localhost:8765`, `1440×900`) | `60 FPS` Metal WebGL, `0` console errors/warnings, `0` failed requests | PASS |

---

## Phase 3: Advanced ADCS, Simulink Flight Model, Malloc-Free ANSI C99 SIL & 100-Run Monte Carlo

1. **$-Z_B$ Zenith Star Tracker & Blinding Model (`adv_star_tracker.m`):** `10"/50"` (`2 Hz`) quaternion measurements with physical Sun (`30°`), Earth-limb (`92.8°`), and slew-rate (`> 1.5°/s`) Keep-Out Zones (KOZs), refining locked 3D accuracy to **`26.2"` (`0.0073°`)**.
2. **Crassidis–Markley USQUE vs. 9-State MEKF (`adv_ukf_vs_mekf.m`):** 19-sigma-point GRP USQUE vs. 9-state MEKF under nominal (`26.9°`, `5400 s`) and large-angle lost-in-space (`95°`, `1800 s`) stress tests. From `95°`, USQUE converges **`5.5×` faster** (`254.8 s` vs. `1406.7 s`) with **`8.2×` lower RMS error** (`1.84°` vs. `15.07°`) while both preserve consistent 3-DoF NEES (`2.74` / `2.85`, ideal `3.0`).
3. **120° Agile Slew — Constrained QP-MPC vs. LQR vs. Quaternion PD (`adv_mpc_lqr_pd.m`):** Condensed convex QP-MPC (`P = 20, M = 6`, DARE terminal cost, geodesic rotation vector) enforces hard RW torque/momentum bounds and the `|ω_i| <= 2.5°/s` Star Tracker rate constraint with **`0.00%` violation** (`2.495°/s` peak, `30.4 s` settling), whereas unconstrained PD (`4.875°/s`, `7.2%` violation) and LQR (`48.71°/s`, `2.4%` violation) exceed the blinding limit.
4. **Programmatic Simulink Flight Model & `malloc`-Free ANSI C99 SIL (`build_adcs_simulink.m`, `fsw_adcs_step.m`, `run_codegen_and_sil.m`):** Five-subsystem `10 Hz` `adcs_flight_sim.slx` and automatically generated standalone ANSI C99 flight code (`14` files, `1757 LOC`, **`0` heap allocations**, `1912 B` static RAM) verified across 2000 closed-loop steps to **`5.12e-13`** bit parity at **`1.48 μs/step`** (`29.4×` faster than MATLAB, `0.0015%` of the `100 ms` cycle budget).
5. **100-Run Parallel Closed-Loop Monte Carlo (`adv_monte_carlo.m`):** Dispersed over random $SO(3)$ attitudes, `3–10°/s` tumbles, `±15%` diagonal / `±5%` off-diagonal inertia perturbations, `±30%` sensor dispersions, and randomized `+25 μT` faults across 10 `parfor` workers — achieving **`100.0%` (`100/100`) PASS** and zero RW saturation.

### Table D. Phase 3 Advanced ADCS Verification Scorecard (`adv_verify_all.m`, `checkcode`: 0 Warnings / 11 Files)

| Module | Verified Metric | Requirement | Measured Value | Status |
| :--- | :--- | :--- | :--- | :---: |
| **Star Tracker** | Availability & KOZ breakdown (`-Z_B`, `2 Hz`) | `10–99%`, active KOZ | `14.1%` (Earth `85.9%`, KOZ `92.8°`; Sun `0.0%`; Rate `0.0%`) | PASS |
| **Star Tracker** | Fused estimation accuracy & unit norm | `< 0.1°`, `< 1e-10` | `0.0073°` (**`26.2"`**), norm err `2.22e-16` | PASS |
| **USQUE vs. MEKF** | Nominal ST RMS & online $b_m$ accuracy | `< 0.1°` & `< 0.5 μT` | MEKF `26.2"` / UKF `26.2"`, max $b_m$ err `0.009 μT` | PASS |
| **USQUE vs. MEKF** | `95°` stress convergence (`< 2°`) & RMS / final err | UKF superiority | UKF `254.8 s` (`1.84°` / `0.156°`) vs. MEKF `1406.7 s` (`15.07°` / `1.088°`) | PASS |
| **USQUE vs. MEKF** | 3-DoF NEES consistency & CPU cost | NEES $\approx 3.0$ | NEES: UKF `2.74` / MEKF `2.85` \| CPU: `0.082` vs. `0.027 ms/step` (`3.04×`) | PASS |
| **120° Slew** | Hard rate bound (`|ω_i| <= 2.5°/s`) & violation | MPC `<= 2.55°/s`, `< 1%` | **MPC `2.495°/s` (`0.00%`)** vs. PD `4.875°/s` (`7.2%`) & LQR `48.71°/s` (`2.4%`) | PASS |
| **120° Slew** | Settling (`1° / 0.1°`), final err & actuator bounds | `< 0.1°`, `<= 1.0 mN·m` | MPC `30.4 / 31.2 s` (`0.00000°`), max `|T_rw| = 0.914 mN·m`, `|h_rw| = 0.091 mN·m·s` | PASS |
| **Simulink Model** | `adcs_flight_sim.slx` + diagram PNG & closed-loop | B-dot `< 0.5°/s`, Nadir `< 0.2°` | B-dot `0.373°/s`, Nadir SS `0.0174°`, ST RMS `0.0091°` (**`32.9"`**) | PASS |
| **ANSI C99 & SIL** | Static code audit (`embedded/codegen/`, 14 files) | `0 malloc`, static RAM | `1757 LOC`, **`0` mallocs**, `1912 B` static state/IO RAM | PASS |
| **ANSI C99 & SIL** | 2000-step C99 vs. MATLAB bit-level SIL | Max diff `< 1e-11` | Max `5.12e-13` ($\Delta q = 2.22\times 10^{-16}$, $\Delta T_{\text{rw}} = 5.42\times 10^{-20}$) | PASS |
| **ANSI C99 & SIL** | Real-time execution speed (`100 ms` budget) | `<< 100 ms` | C99 **`1.48 μs/step`** vs. MATLAB `43.4 μs` (**`29.4×`**, `0.0015%` budget) | PASS |
| **Monte Carlo** | 100-run parallel dispersed campaign (`114.6 s`) | Pass rate `>= 95%` | **`100.0%` (`100/100 PASS`)** | PASS |
| **Monte Carlo** | 95th-percentile performance & zero RW saturation | Nadir `< 0.2°`, `< 15 mN·m·s` | B-dot `0.338°/s`, Nadir SS `0.0251°`, Settle `51.0 s`, FDI `0.19 s`, max `|h_rw| = 0.346 mN·m·s` | PASS |

---

## Phase 4: Real-Time Live Physics Engine & Native ANSI C99 SIL Web Simulator (`visualization/web/`, `embedded/fsw_sil_daemon.c`)

Upgrades the browser 3D Mission Control Simulator into a unified **`[LIVE SANDBOX | MATLAB REPLAY]`** hybrid platform powered by a pure ES-module 10 Hz RK4 dynamics engine (`live_physics.js`) and a persistent zero-`malloc` native ANSI C99 SIL daemon (`embedded/fsw_sil_daemon.c`) exposed via `GET /api/sil_status` and `POST /api/fsw_step` on `server.mjs`.

### Table E. Phase 4 Live Physics & Native ANSI C99 SIL End-to-End QA

| Component | Verified Metric / Scenario | Measured Value | Status |
| :--- | :--- | :--- | :---: |
| **Native C99 SIL Daemon** | `embedded/fsw_sil_daemon.c` audit & build | `clang -O2 -std=c99`, `0` warnings, **`0` `malloc`/`free`**, `1757 LOC` | PASS |
| **SIL HTTP API** | `GET /api/sil_status` & `POST /api/fsw_step` (`136` in → `103` out) | `200 OK`, `available: true`, `malloc_count: 0`, `q_norm = 1.000000`, avg `6.06 μs/step` | PASS |
| **JS ↔ ANSI C99 Parity** | Parallel live `|JS float64 − ANSI C99|` bit difference | `5.33e-15` (API) / **`1.08e-19`** (live HUD) | PASS |
| **Live Nadir Capture** | Default `LIVE SANDBOX` (`[35°, -25°, 45°]` → Nadir + ST Lock) | Target err `65.3° → 0.051°`, MEKF **`40"`**, `★ ST LOCK · 40"` (`t = 49.4 s`) | PASS |
| **Live Fault & FDI (C99 SIL)** | `FDI OFF` + `X: +25 μT` (ST blind) → `FDI ON` isolation | `FDI OFF`: MEKF `5.42°` → `FDI ON`: `X · ISOL` (`NIS 74.4`), recovery to **`56"`** | PASS |
| **Cockpit & Custom Actions** | `Custom R/P/Y [35°, -25°, 40°]`, `Kick Tumble`, `Jump Eclipse` | Custom target `4.92° → 157"` (MEKF `19"`), `Kick`: `0.06 → 5.63°/s`, `● ECLIPSE` | PASS |
| **Browser & Regression QA** | Chrome Metal WebGL (`1440×900`, `LIVE SANDBOX` ↔ `MATLAB REPLAY`) | **`60 FPS`**, **`0`** console/page/network errors, `0.0 px` top-bar overlap | PASS |

---

## Phase 5 & Phase 8: Q1 IEEE TAES Manuscript & 24-Slide 16:9 Beamer Defense Deck (`docs/`)

Consolidates all verified Phase 1–7 mathematical theory, numerical metrics, and figures into a reproducible Q1 LaTeX publication package (`docs/build_docs.sh`):

1. **Q1 IEEE TAES Flagship Manuscript ([cubesat_adcs_ieee.pdf](docs/paper/cubesat_adcs_ieee.pdf) / [cubesat_adcs_ieee.tex](docs/paper/cubesat_adcs_ieee.tex)):** `21` pages (`IEEEtran` journal, `11.0 MiB`), **11 sections**, **6 formal propositions with proofs** (passive quaternion duality, tilted-dipole invariant, 2-vector Fisher CRLB, B-Dot/MTQ Lyapunov passivity, $J_2$ SSO precession & Edelbaum low-thrust optimality, and variable-mass 6-DoF CG-offset BBQ-roll RW momentum bound), **3 formal algorithms** (condensed QP-MPC, malloc-free `fsw_adcs_step`, `< 2.0°` ADCS-gated autonomous orbital maneuver state machine), **20 figures** (including 2× `2880×1800` live WebGL captures), **8 booktabs tables**, and **`37/37` cited peer-reviewed references** ([references.bib](docs/references.bib)).
2. **24-Slide 16:9 Hybrid Aerospace Beamer Deck ([cubesat_adcs_slides.pdf](docs/slides/cubesat_adcs_slides.pdf) / [cubesat_adcs_slides.tex](docs/slides/cubesat_adcs_slides.tex)):** `3` deep-space dark showcase slides (`1, 21, 24`) + `21` crisp light technical slides covering Phases 1–7, Master Scorecard, and Engineering Roadmap.

### Table F. Phase 5 & Phase 8 Publication & Presentation QA

| Component | Verified Metric / Audit | Measured Value | Status |
| :--- | :--- | :--- | :---: |
| **Build Script** | `bash docs/build_docs.sh` clean end-to-end build | Exit `0`, both PDFs compiled cleanly (`chmod +x`) | PASS |
| **IEEE Manuscript** | `docs/paper/cubesat_adcs_ieee.pdf` structure & size | **`21` pages**, US Letter (`612 × 792 pts`), `11.0 MiB`, complete metadata | PASS |
| **IEEE Build Logs** | LaTeX / BibTeX / `hyperref` / overflow audit | **`0` errors**, **`0` warnings**, **`0` BibTeX warnings** (`37/37` cited), **`0` `Overfull \hbox/\vbox`** | PASS |
| **IEEE Visual QA** | Page-by-page `pdftoppm` inspection (pp. 1, 13–21) | 11 sections, 6 proofs, 3 algorithms, 20 figures, 8 tables, balanced 2-col refs | PASS |
| **Beamer Deck** | `docs/slides/cubesat_adcs_slides.pdf` structure & logs | **`24` slides**, 16:9 (`453.543 × 255.118 pts`), `10.3 MiB`, **`0` errors/warnings/overfulls** | PASS |
| **Beamer Visual QA** | Slide-by-slide `pdftoppm` inspection (slides 1–2, 15–24) | 100% metric alignment with Phases 1–7, zero clipping or text overlap | PASS |

---

## Phase 6: Unified Parametric Scenario Engine & 4-Tab Web Scenario Builder (`scenarios/`, `load_scenario.m`, `visualization/web/`)

Unifies MATLAB (`load_scenario.m`, `run_scenario.m`, `compare_scenarios.m`) and the Three.js WebGL + ANSI C99 SIL simulator (`GET/POST /api/scenarios`, 4-tab Scenario Builder modal, live `1U / 3U / 6U` mesh morphing) around a single `schema_version: 1` JSON specification with automatic physical derivations ($r_0, \omega_0, \rho_{\text{atm}}, \theta_{\text{KOZ}}$):

| Scenario ID (`scenarios/*.json`) | Bus | Orbit ($h$, $i$) | $\rho_{\text{atm}}$ [kg/m³] | MEKF SS [°] | FDI FT / Naive [°] | Detumble → Nadir SS | Peak $\|h_{\text{rw}}\|$ [mN·m·s] | ST Lock |
| :--- | :---: | :--- | :---: | :---: | :---: | :--- | :---: | :---: |
| **`default_1u_leo_512km`** | `1U` | `512 km`, `83.0°` | `5.00e-13` | `0.606°` | `0.482°` / `28.00°` | `6.41 → 0.105°/s`, `0.0029°` | `0.081 / 15.0` | `14.1%` |
| **`3u_sso_earth_obs`** | `3U` | `600 km`, `97.8°` | `1.15e-13` | `0.453°` | `0.543°` / `27.47°` | `6.41 → 2.046°/s`, `0.0222°` | `1.651 / 40.0` | `75.2%` |
| **`iss_400km_high_drag`** | `1U` | `408 km`, `51.6°` | `2.83e-12` | `0.478°` | `0.297°` / `19.85°` | `12.03 → 0.788°/s`, `0.0186°` | `0.224 / 15.0` | `13.5%` |
| **`fault_storm_stress`** | `1U` | `512 km`, `83.0°` | `5.00e-13` | *(10× residual dipole, 2× gyro bias, `±35 μT` triple-fault storm preset)* | — | — | — | — |

### Table G. Phase 6 Unified Parametric Scenario Engine QA

| Component | Verified Metric / Scenario | Measured Value | Status |
| :--- | :--- | :--- | :---: |
| **MATLAB Scenario Engine** | `checkcode` (`load_scenario`, `run_scenario`, `compare_scenarios`) | **`0` warnings/issues** (`3/3` files), baseline `.mat` files untouched | PASS |
| **MATLAB 3-Scenario Benchmark** | `default_1u_leo_512km`, `3u_sso_earth_obs`, `iss_400km_high_drag` + `scenario_comparison.png` | `4/4` valid JSONs, 3 isolated runs + 15 ADCS PNGs + 2×2 benchmark PNG | PASS |
| **Node Scenario REST API** | `GET/POST /api/scenarios` + path-traversal security test | `4/4` presets listed, `../evil` rejected with **`400`**, atomic disk save verified | PASS |
| **3U SSO + ANSI C99 SIL** | Browser `3u_sso_earth_obs` → `[ANSI C99 SIL Live]` (`1440×900`) | 3U bus + `600 km / 97.8°` ECI ring, **`5.00 μs/step`**, `\|JS − C99\| = 6.94e-18`, **`60 FPS`** | PASS |
| **Scenario Builder & Save** | 4 tabs, `alt_km = 550` live derivation, `Save to scenarios/`, `Apply & Restart` | `r0: 6928.1 km`, `ρ_atm: 2.65e-13 kg/m³` live update, JSON persisted & applied | PASS |
| **Browser & Regression QA** | Chrome Metal WebGL (`1440×900`, `LIVE SANDBOX` ↔ `MATLAB REPLAY`) | **`60 FPS`**, **`0`** console/page/network errors, `0` orphan daemons | PASS |

---

## Phase 7: Coupled 6-DoF Orbital Mechanics, Dual Propulsion & Autonomous GNC (`orbital_gnc/`, `main_orbital_gnc.m`, `visualization/web/`)

Elevates the circular-LEO kinematics into a full **coupled 6-DoF Cowell RK4 ECI propagator** ($J_2, J_3, J_4$ zonal harmonics, co-rotating exponential drag, cylindrical-umbra eclipse SRP, Tsiolkovsky variable mass $\dot{m} = -F/(I_{\text{sp}} g_0)$ and inertia $J(m)$, `< 2.0°` ADCS firing interlock, and `1.5 mm` CG-offset disturbance torque of `0.901 mN·m` actively rejected by 3-axis RWs + MTQ unloading) across both MATLAB (`main_orbital_gnc.m`, 10/10 PASS) and the live 60 FPS Three.js WebGL simulator (3D De Laval nozzle, custom GLSL Chemical/Ion plumes, real-time morphing 3D osculating ellipses, `Ap/Pe` markers, `150×` warp, and `Orbit Alt & Δv` live chart).

### Table H. Phase 7 Coupled 6-DoF Orbital Mechanics, Dual Propulsion & Live WebGL QA

| Component | Verified Metric / Scenario | Requirement | Measured Value | Status |
| :--- | :--- | :--- | :--- | :---: |
| **MATLAB Static & Schema** | `checkcode` (`6` files), `scenarios/*.json` (`4` presets) & baseline `.mat` | `0` issues, valid `"propulsion"`, untouched baseline | **`0` warnings/issues**, `4/4` valid JSONs, `simulation_results.mat` untouched | PASS |
| **MATLAB M1 Hohmann** | `512 → 650 km` 2-burn Chemical (`0.50 N`, `I_sp = 220 s`) | `650±3 km`, `e < 0.01`, Tsiol `< 0.5%`, `0` gate viol. | SMA `648.11 km`, `e = 0.00055`, `Δv = 77.83 m/s` (Vis-Viva `75.04`), Tsiol `0.0000%`, max align `1.999°` | PASS |
| **MATLAB M2 Deorbit** | 180° retrograde deorbit (`512 km → < 120 km`) | `< 120 km` entry, realistic drag spike | Min alt **`103.52 km`** (`t = 42.7 min`), `Δv = 115.59 m/s`, peak drag `5.33e-3 m/s²` (`19,779×` $\rho$) | PASS |
| **MATLAB M3 Plane + $J_2$** | `+1.0°` inclination & 10-orbit `3U SSO` (`600 km / 97.8°`) | `|Δi| <= 0.05°`, $J_2$ `< 5%` | `i = 83.9958°` (err `0.0042°`, `Δv = 133.60 m/s`), `dΩ/dt = +0.9894°/day` vs. `+0.9872°/day` (**`0.23%`**) | PASS |
| **MATLAB M4 Ion + ISS SK** | 12-orbit Ion spiral (`5 mN`) & 20-orbit ISS `408 km` SK | Edelbaum `< 5%`, SK `|Δh| < 0.20 km` | `+284.3 km` (`13.93 g` Xe, Edelbaum **`0.09%`**); ISS SK max `|Δh| = 0.0533 km` vs. `-0.287 km` free decay | PASS |
| **MATLAB 6-DoF & Visual QA** | `0.901 mN·m` CG-offset torque & 5× 200 DPI PNGs (`orb_01..05.png`) | Zero RW saturation (`< 15 mN·m·s`), `0` overlap | Peak `|h_rw| = 3.56 / 15.0 mN·m·s` (`23.7%`), `5/5` PNGs publication-clean | PASS |
| **WebGL Test 1 (Hohmann)** | Live Chrome Metal WebGL (`1440×900`): `Hohmann +138km` @ `30×` | `SLEW → BURN`, amber plume, apogee climb | `↻ SLEW TO BURN → 🔥 BURN ACTIVE` (`Align 0.0°`), Apogee `512 → 592.9 km`, `Δv = 22.5 m/s`, fuel `96.0%` | PASS |
| **WebGL Test 2 (Ion Spiral)** | `Electric Ion 5mN` + `Ion Spiral` live switch | Cyan plasma plume, low propellant flow | `⚡ ION BURN · 5.0 mN`, cyan/electric-blue plasma plume, `Δv Rem = 4243 m/s`, fuel `95.5%` | PASS |
| **WebGL Test 3 (Deorbit)** | Reset → `Chemical` → `Deorbit <120km` @ `60×` | 180° retrograde plume, Perigee `< 120 km` | 180° retrograde slew + live plume, Perigee `512 → 98.4 km` (`< 120 km`), `Δv = 118.4 m/s`, `e = 0.0309` | PASS |
| **WebGL Test 4 & Regression** | `ANSI C99 SIL Live`, Builder Tab 4, `MATLAB REPLAY`, Chrome QA | `< 1e-10` parity, `60 FPS`, `0` errors/overlap | **`5.00 μs/step`**, `\|JS − C99\| = 5.55e-17`, Tab 4 populated, Replay M1–M3 clean, **`60 FPS`**, **`0`** errors, `0 px` overlap | PASS |

---

## Contributing & Open-Source Community

Contributions from aerospace students, researchers, embedded flight-software engineers, and WebGL developers are warmly welcomed! See **[CONTRIBUTING.md](CONTRIBUTING.md)** and **[ROADMAP.md](ROADMAP.md)** for our three contribution tracks:

1. **Zero-Code / Beginner (`good first issue`):** Submit new `1U / 3U / 6U` mission presets in `scenarios/*.json` or improve documentation & translations.
2. **ADCS & Astrodynamics Research (`research`):** Add nonlinear estimators (IEKF, Particle Filters), controllers (SMC, RL/PPO, embedded OSQP), atmospheric/gravity models (NRLMSISE-00, EGM96), or Clohessy–Wiltshire rendezvous.
3. **Embedded HIL & WebGL (`embedded-hil`, `webgl`):** Port `embedded/codegen/` (`0-malloc` C99) to STM32H7/FreeRTOS with UART/CCSDS HIL bridges, or add 2D ground-track & power/link-budget panels to the Three.js cockpit.

Every Pull Request is automatically checked by our 4-job GitHub Actions CI pipeline ([ci.yml](.github/workflows/ci.yml)):
`bash scripts/ci_test_c99_sil.sh` · `node scripts/ci_validate_scenarios.mjs` · `node scripts/ci_test_physics.mjs` · `python3 scripts/ci_check_links.py`

---

## Citation

If you use this codebase, simulation scenarios, or IEEE manuscript in your research, please use GitHub's **"Cite this repository"** button ([CITATION.cff](CITATION.cff)) or the BibTeX entry below:

```bibtex
@software{celik2026cubesat_adcs_gnc,
  author       = {\c{C}elik, Enes},
  title        = {{6-DoF CubeSat ADCS, Dual-Propulsion Orbital GNC \& Live 3D WebGL Engineering Suite}},
  year         = {2026},
  version      = {1.0.0},
  institution  = {Department of Astronautical Engineering},
  url          = {https://github.com/nsclk/Attitude-Determination-And-Control}
}
```

---

## License & Author

* **Software Source Code** (`src/`, `adcs/`, `advanced_adcs/`, `orbital_gnc/`, `embedded/`, `simulink/`, `visualization/`, `scenarios/`, `scripts/`): **[Apache License 2.0](LICENSE)**
* **Academic Manuscript, Beamer Slides & Figures** (`docs/`, `results/`): **[CC BY 4.0](LICENSE-DOCS)**

**Enes Çelik** — Department of Astronautical Engineering
