%% ========================================================================
%  Phase 3: Advanced CubeSat ADCS Engineering Suite
%  Star Tracker Fusion | USQUE (UKF) vs MEKF | Constrained MPC vs LQR/PD
%  Simulink Closed-Loop Model | Malloc-Free ANSI C99 SIL | 100-Run MC
% =========================================================================
%  Pipeline:
%    0. Load verified Problem 1-5 & Phase 2 ADCS Suite datasets
%    1. Zenith Star Tracker & Exclusion-Zone Blinding Simulation
%    2. Crassidis-Markley USQUE (UKF) vs 9-State MEKF Benchmark
%    3. 120-deg Agile Slew: Constrained MPC vs LQR vs Quaternion PD
%    4. Programmatic 5-Subsystem Simulink Flight Model (adcs_flight_sim.slx)
%    5. Standalone Malloc-Free ANSI C99 Codegen & Native SIL Verification
%    6. 100-Run Parallel Closed-Loop Monte Carlo Dispersion Campaign
%    7. Quantitative Engineering Scorecard & Result Archive (.mat)
%    8. Publication Figures (5x 200 DPI PNGs + Simulink Block Diagram PNG)
% =========================================================================

clear; clc; close all;

project_root = fileparts(mfilename('fullpath'));
addpath(fullfile(project_root, 'src'));
addpath(fullfile(project_root, 'adcs'));
addpath(fullfile(project_root, 'advanced_adcs'));
addpath(fullfile(project_root, 'simulink'));
addpath(fullfile(project_root, 'embedded'));

fprintf('==============================================================================\n');
fprintf('  STARTING PHASE 3 ADVANCED CUBESAT ADCS ENGINEERING SUITE\n');
fprintf('==============================================================================\n');
phase3_tic = tic;

%% 0. Load Verified Baseline & Phase 2 ADCS Datasets
base_mat_file  = fullfile(project_root, 'results', 'simulation_results.mat');
suite_mat_file = fullfile(project_root, 'results', 'adcs_suite_results.mat');

if exist(base_mat_file, 'file') ~= 2
    error('Missing %s. Run main_simulation.m first.', base_mat_file);
end
if exist(suite_mat_file, 'file') ~= 2
    error('Missing %s. Run main_adcs_suite.m first.', suite_mat_file);
end

fprintf('[0/8] Loading verified Problem 1-5 & Phase 2 ADCS datasets...\n');
base_data  = load(base_mat_file, 'params', 'p1', 'p2', 'p4', 'p5');
suite_data = load(suite_mat_file, 'cfg', 'env');

params = base_data.params;
p1     = base_data.p1;
p2     = base_data.p2;
p4     = base_data.p4;
p5     = base_data.p5;
cfg    = suite_data.cfg;
env    = suite_data.env;
clear base_data suite_data;

% Keep paths anchored to current project_root
params.project_root = project_root;
params.results_dir  = fullfile(project_root, 'results');
params.figures_dir  = fullfile(params.results_dir, 'figures');
cfg.base            = params;
cfg.adcs_fig_dir    = fullfile(params.results_dir, 'adcs_figures');

acfg = adv_config(cfg);
if ~exist(acfg.adv_fig_dir, 'dir')
    mkdir(acfg.adv_fig_dir);
end

%% 1. Zenith Star Tracker & Exclusion-Zone Blinding Simulation
fprintf('[1/8] Running -Z_B Zenith Star Tracker Simulation (Sun/Earth/Rate KOZ)...\n');
t_mod = tic;
st_sim = adv_star_tracker(acfg, p2.q, env.w_bi_true, env);
fprintf('      Completed in %.2f s (Availability = %.1f%% | Sun = %.1f%%, Earth = %.1f%%, Rate = %.1f%%).\n', ...
    toc(t_mod), st_sim.avail_pct, st_sim.sun_blind_pct, st_sim.earth_blind_pct, st_sim.rate_blind_pct);

%% 2. Crassidis-Markley USQUE (UKF) vs 9-State MEKF Benchmark
fprintf('[2/8] Running USQUE (UKF) vs 9-State MEKF (Nominal 26.9 deg + Stress 95 deg)...\n');
t_mod = tic;
ukf_bench = adv_ukf_vs_mekf(acfg, p1, p2, p4, p5, env, st_sim);
fprintf('      Completed in %.2f s (Nom ST: MEKF=%.1f" / UKF=%.1f" | Stress conv: MEKF=%.1f s / UKF=%.1f s).\n', ...
    toc(t_mod), ukf_bench.nom.rms_mekf_st_deg * 3600.0, ukf_bench.nom.rms_ukf_st_deg * 3600.0, ...
    ukf_bench.stress.conv_time_mekf_s, ukf_bench.stress.conv_time_ukf_s);

%% 3. 120-deg Agile Retargeting Slew: Constrained MPC vs LQR vs PD
fprintf('[3/8] Running 120-deg Agile Slew Benchmark (Constrained MPC vs LQR vs PD)...\n');
t_mod = tic;
ctrl_bench = adv_mpc_lqr_pd(acfg);
fprintf('      Completed in %.2f s (Peak |w|: MPC=%.2f, LQR=%.2f, PD=%.2f deg/s | MPC t_1deg=%.1f s).\n', ...
    toc(t_mod), ctrl_bench.mpc.peak_rate_deg_s, ctrl_bench.lqr.peak_rate_deg_s, ...
    ctrl_bench.pd.peak_rate_deg_s, ctrl_bench.mpc.settling_1deg_s);

%% 4. Programmatic 5-Subsystem Simulink Flight Model
fprintf('[4/8] Building & Simulating 5-Subsystem Simulink Model (adcs_flight_sim.slx)...\n');
t_mod = tic;
slx_info = build_adcs_simulink(acfg, p4, env, st_sim);
fprintf('      Completed in %.2f s (Detumble=%.3f deg/s, Nadir SS=%.4f deg, ST Est=%.1f").\n', ...
    toc(t_mod), slx_info.detumble_rate_deg_s, slx_info.nadir_ss_err_deg, ...
    slx_info.st_ss_est_err_deg * 3600.0);

%% 5. Standalone Malloc-Free ANSI C99 Codegen & Native SIL Verification
fprintf('[5/8] Generating Malloc-Free ANSI C99 FSW & Running Native SIL (%d steps)...\n', acfg.sil_steps);
t_mod = tic;
sil = run_codegen_and_sil(acfg, slx_info);
fprintf('      Completed in %.2f s (%d LOC, %d mallocs, max diff=%.2e, C=%.2f us/step, %.1fx).\n', ...
    toc(t_mod), sil.total_loc, sil.malloc_count, sil.max_overall_diff, ...
    sil.c_us_per_step, sil.speedup_x);

%% 6. 100-Run Parallel Closed-Loop Monte Carlo Dispersion Campaign
fprintf('[6/8] Running %d-Run Parallel Closed-Loop Monte Carlo Campaign...\n', acfg.mc_runs);
t_mod = tic;
mc = adv_monte_carlo(acfg, p4, env);
fprintf('      Completed in %.2f s (Pass Rate = %.1f%%, Max |h_rw| = %.2f mN*m*s).\n', ...
    toc(t_mod), mc.pass_rate_pct, max(mc.max_h_rw_mNms));

%% 7. Quantitative Verification Scorecard & Archive Results
fprintf('[7/8] Running Phase 3 Quantitative Engineering Verification...\n');
adv_report = adv_verify_all(acfg, st_sim, ukf_bench, ctrl_bench, slx_info, sil, mc);

adv_mat_file = fullfile(params.results_dir, 'advanced_adcs_results.mat');
save(adv_mat_file, 'acfg', 'st_sim', 'ukf_bench', 'ctrl_bench', ...
    'slx_info', 'sil', 'mc', 'adv_report', '-v7.3');
fprintf('Saved Phase 3 Advanced ADCS dataset to:\n  %s\n', adv_mat_file);

%% 8. Generate 5 Publication Figures (200 DPI PNG)
fprintf('[8/8] Generating 5 Phase 3 Publication Figures (200 DPI)...\n');
t_mod = tic;
adv_figs = adv_plot_suite(acfg, st_sim, ukf_bench, ctrl_bench, slx_info, sil, mc, true);
fprintf('      Visualization completed in %.2f s (%d PNGs + Simulink diagram).\n', ...
    toc(t_mod), numel(adv_figs.pngs));

fprintf('\n==============================================================================\n');
fprintf('  PHASE 3 ADVANCED ADCS SUITE COMPLETED IN %.2f SECONDS  |  STATUS: %s\n', ...
    toc(phase3_tic), ternary_status(adv_report.all_passed));
fprintf('==============================================================================\n');

function s = ternary_status(ok)
    if ok
        s = 'ALL PASS';
    else
        s = 'CHECK FAILURES';
    end
end
