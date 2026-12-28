# Project Roadmap & Open-Source Contribution Ideas

This roadmap outlines planned milestones and high-impact areas where external contributors, university CubeSat teams, and researchers can extend the **6-DoF CubeSat ADCS & Orbital GNC Engineering Suite**.

---

## Completed Baseline (`v1.0.0`)

- [x] **Phase 1:** Core Problem 1–5 dynamics, Euler / Quaternion / MRP equivalence & tilted dipole (`≤ 1.27e-15`)
- [x] **Phase 2:** IGRF-13, eclipse umbra, TRIAD/QUEST vs. Fisher CRLB, 9-state MEKF, $\chi^2$ NIS FDI (`58.7×`), B-Dot + RW/MTQ Nadir (`0.0029°`)
- [x] **Phase 3:** Zenith Star Tracker (`26.2"`), USQUE vs. MEKF (`95°` stress), constrained QP-MPC (`120°`, `0.00%` rate violation), Simulink model, `0-malloc` ANSI C99 SIL (`1.48 μs/step`), `100/100` Monte Carlo
- [x] **Phase 4:** Live 60 FPS Three.js WebGL + persistent native ANSI C99 SIL cockpit
- [x] **Phase 6:** Unified `schema_version: 1` JSON Parametric Scenario Engine (`1U/3U/6U` bus morphing)
- [x] **Phase 7:** Coupled 6-DoF Cowell RK4 ($J_2\text{--}J_4$, co-rotating drag, SRP, Tsiolkovsky), Dual Chemical/Ion propulsion, `< 2.0°` ADCS burn gate (`10/10 PASS`) & live GLSL plumes / morphing orbits
- [x] **Phase 5 & 8:** Q1 IEEE TAES manuscript (`21 pp.`, `37` refs, `6` proofs, `3` algorithms) & 24-slide 16:9 Beamer defense deck
- [x] **Phase 9:** Dual Apache-2.0 / CC-BY-4.0 licensing, `CITATION.cff`, 3-tier contributor guides & 4-job GitHub Actions CI

---

## Upcoming Milestones (Open for Community PRs!)

### `v1.1` — Community Mission Library & Ground Operations (`good first issue`, `webgl`)
- [ ] **Expanded Scenario Library (`scenarios/`):** Add `6u_vleo_300km_drag.json`, `2u_equatorial_iot.json`, `6u_cislunar_transfer.json`, and `3u_dusk_dawn_sso.json` presets.
- [ ] **Ground Stations & 2D Ground Track:** Add configurable ground stations (lat/lon/min-elevation), real-time pass visibility cones in Three.js, and a synchronized 2D equirectangular ground-track overlay.
- [ ] **Power, Solar Array & Link Budget:** Couple spacecraft attitude & eclipse state to solar panel incidence angles, Li-Ion battery State-of-Charge (SOC), and S/X-band downlink margins.

### `v1.2` — High-Fidelity Environment & Research Algorithms (`research`)
- [ ] **Atmospheric & Gravity Upgrades:** Optional NRLMSISE-00 / Harris–Priester density models (`F10.7`, `Ap` solar flux inputs) and higher-degree EGM96/EGM2008 spherical harmonics.
- [ ] **Nonlinear Estimators & Robust Control:** Invariant EKF (IEKF), Sliding-Mode Control (SMC), $H_\infty$ loop shaping, and RL-based (PPO/SAC) fault-tolerant detumbling benchmarks.
- [ ] **Coupled Structural & Fluid Dynamics:** Flexible solar-array modal vibration, propellant slosh pendulum coupling during chemical burns, and RW static/dynamic imbalance micro-jitter.
- [ ] **Multi-Sensor FDI:** Extend $\chi^2$ NIS FDI beyond magnetometers to gyroscope bias-drift jumps and Star Tracker false-lock spoofing.

### `v1.3` — Embedded C99 Orbital GNC & Hardware-in-the-Loop (`embedded-hil`)
- [ ] **6-DoF Orbital GNC in ANSI C99:** Port `orb_missions` burn state machine & osculating Keplerian converter into `0-malloc` ANSI C99 flight code.
- [ ] **Embedded OSQP / Active-Set QP-MPC in C99:** Code-generate the `120°` constrained geodesic MPC controller for real-time MCU execution.
- [ ] **MCU HIL Bridges:** Reference STM32H7 / Teensy / FreeRTOS firmware projects communicating over UART/UDP with `visualization/web/server.mjs` using CCSDS Space Packet framing.

### `v2.0` — Multi-Spacecraft Formation Flying & Rendezvous (`research`, `webgl`)
- [ ] **Clohessy–Wiltshire (CW) Relative Motion:** Chaser–Target 6-DoF relative navigation, keep-out ellipsoid constraints, and autonomous glideslope rendezvous / docking in MATLAB and Three.js.
- [ ] **Walker Constellations:** Multi-satellite phase maintenance with autonomous electric drag-makeup station-keeping.

---

Want to claim an item? Open an issue using our [Feature Request Template](.github/ISSUE_TEMPLATE/feature_request.yml) or comment on an existing roadmap issue!
