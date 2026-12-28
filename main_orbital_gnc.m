%% ========================================================================
%  Phase 7: 6-DoF Coupled Orbital Mechanics, Dual Propulsion & Autonomous GNC
%  ECI Cowell RK4 (J2/J3/J4 + Drag + Eclipse SRP) | Chemical & Electric Ion
%  Variable Mass/Inertia | 0.75 mN*m Offset Torque | <2 deg ADCS Burn Gate
% =========================================================================
%  Pipeline:
%    1. Load 1U LEO 512 km orbital & propulsion configuration (orb_config)
%    2. Execute all 4 autonomous orbital GNC missions (orb_missions):
%       - Mission 1: 2-Burn Finite-Thrust Hohmann Orbit Raising (512->650 km)
%       - Mission 2: Controlled Retrograde Deorbit & Re-entry (<120 km)
%       - Mission 3: Plane Change (+1.0 deg) & 10-Orbit 3U SSO J2 Precession
%       - Mission 4: 12-Orbit Electric Ion Spiral & ISS 408 km Station-Keeping
%    3. Run 10-check quantitative engineering scorecard & export 5x 200 DPI
%       publication figures under results/orbital_figures/orb_01..05.png
%    4. Save complete dataset to results/orbital_gnc_results.mat
% =========================================================================

clear; clc; close all;

project_root = fileparts(mfilename('fullpath'));
addpath(project_root);
addpath(fullfile(project_root, 'src'));
addpath(fullfile(project_root, 'adcs'));
addpath(fullfile(project_root, 'advanced_adcs'));
addpath(fullfile(project_root, 'orbital_gnc'));

fprintf('=========================================================================================\n');
fprintf('  STARTING PHASE 7: 6-DoF COUPLED ORBITAL MECHANICS, PROPULSION & AUTONOMOUS GNC SUITE\n');
fprintf('=========================================================================================\n');
t_total = tic;

%% 1. Build Phase 7 Orbital & Propulsion Configuration
ocfg = orb_config('default_1u_leo_512km');
fprintf('Spacecraft: %s (%s) | m_dry=%.2f kg, m_prop=%.2f kg | Chem=%.2f N (%.0f s) | Ion=%.1f mN (%.0f s)\n', ...
    ocfg.scenario_name, ocfg.spacecraft_class, ocfg.m_dry_kg, ocfg.m_prop0_kg, ...
    ocfg.chem_thrust_N, ocfg.chem_isp_s, ocfg.elec_thrust_N * 1e3, ocfg.elec_isp_s);
fprintf('Thruster CG-Offset: [%.1f, %.1f, %.1f] mm | Burn Align Gate: <= %.1f deg | J2/J3/J4: ON\n\n', ...
    ocfg.r_thr_offset_m(1)*1e3, ocfg.r_thr_offset_m(2)*1e3, ocfg.r_thr_offset_m(3)*1e3, ...
    ocfg.burn_align_tol_deg);

%% 2. Run All 4 Autonomous 6-DoF Orbital GNC Missions
missions = orb_missions(ocfg);

%% 3. Quantitative Engineering Verification & 5 Publication Figures (200 DPI)
fprintf('\nGenerating 5 publication figures (200 DPI) in %s...\n', ocfg.fig_dir);
t_plot = tic;
[orb_report, orb_figs] = orb_verify_and_plot(ocfg, missions, false);
fprintf('Generated %d figures in %.2f s:\n', numel(orb_figs.pngs), toc(t_plot));
for k = 1:numel(orb_figs.pngs)
    fprintf('  - %s\n', orb_figs.pngs{k});
end

%% 4. Archive Complete Phase 7 Results (.mat)
save(ocfg.mat_path, 'ocfg', 'missions', 'orb_report', 'orb_figs', '-v7.3');
fprintf('\nSaved Phase 7 dataset to:\n  %s\n', ocfg.mat_path);

if orb_report.all_passed
    status_str = 'ALL 10/10 PASS';
else
    status_str = sprintf('%d/%d PASS - CHECK FAILURES', orb_report.n_passed, orb_report.n_total);
end

fprintf('=========================================================================================\n');
fprintf('  PHASE 7 ORBITAL GNC SUITE COMPLETED IN %.2f SECONDS  |  STATUS: %s\n', ...
    toc(t_total), status_str);
fprintf('=========================================================================================\n');
