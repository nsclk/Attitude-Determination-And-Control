%% ========================================================================
%  Full 1U CubeSat ADCS Engineering Suite
%  Built on top of the Verified Unified Problem 1-5 Baseline
% =========================================================================
%  Pipeline:
%    0. Load or generate baseline Problem 1-5 trajectory & magnetometer dataset
%    1. Space Environment & Sensors (IGRF-13, Sun/Eclipse, Gyro, Disturbances)
%    2. Static Attitude Estimators (TRIAD raw/calibrated, QUEST / Davenport)
%    3. 9-State Multiplicative EKF (Attitude + Gyro Bias + Online Mag Bias)
%    4. Fault Detection, Isolation & Fault-Tolerant MEKF (3 Mag Faults)
%    5. Closed-Loop Active Control (B-Dot Detumbling + RW/MTQ Nadir Pointing)
%    6. Quantitative Verification Scorecard & Result Archive (.mat)
%    7. Publication Figures (5 PNGs) & 3D Mission Control Simulator (MP4/GIF/PNG)
% =========================================================================

clear; clc; close all;

project_root = fileparts(mfilename('fullpath'));
addpath(fullfile(project_root, 'src'));
addpath(fullfile(project_root, 'adcs'));

fprintf('==========================================================================\n');
fprintf('  STARTING FULL CUBESAT ADCS ENGINEERING SUITE\n');
fprintf('==========================================================================\n');
suite_tic = tic;

%% 0. Load Verified Problem 1-5 Baseline (or Execute src/ Pipeline if Missing)
base_mat_file = fullfile(project_root, 'results', 'simulation_results.mat');
if exist(base_mat_file, 'file') == 2
    fprintf('[0/7] Loading verified Problem 1-5 dataset from results/simulation_results.mat...\n');
    base_data = load(base_mat_file, 'params', 'p1', 'p2', 'p3', 'p4', 'p5');
    params = base_data.params;
    p1     = base_data.p1;
    p2     = base_data.p2;
    p3     = base_data.p3;
    p4     = base_data.p4;
    p5     = base_data.p5;
    % Keep paths anchored to the current project_root
    params.project_root = project_root;
    params.results_dir  = fullfile(project_root, 'results');
    params.figures_dir  = fullfile(params.results_dir, 'figures');
    clear base_data;
else
    fprintf('[0/7] Baseline dataset not found; running Problem 1-5 pipeline (n = 6)...\n');
    params = config_params(6);
    if ~exist(params.results_dir, 'dir')
        mkdir(params.results_dir);
    end
    p1 = sim_p1_attitude_dynamics(params);
    p2 = sim_p2_quaternions(params, p1);
    p3 = sim_p3_mrp(params, p2);
    p4 = sim_p4_magnetic_field(params);
    p5 = sim_p5_magnetometer(params, p1, p4);
    base_report = verify_simulation(params, p1, p2, p3, p4, p5);
    save(base_mat_file, 'params', 'p1', 'p2', 'p3', 'p4', 'p5', 'base_report', '-v7.3');
end

cfg = adcs_config(params);

%% 1. Space Environment & Multi-Sensor Simulation
fprintf('[1/7] Running Space Environment (IGRF-13, Eclipse, Sun, Gyro, Disturbances)...\n');
t_mod = tic;
env = adcs_space_environment(cfg, p1, p4);
fprintf('      Completed in %.2f s (eclipse = %.1f s, IGRF RMSE = %.2f uT).\n', ...
    toc(t_mod), env.eclipse_duration, env.igrf_mag_rmse_uT);

%% 2. Static Attitude Estimators (TRIAD & QUEST)
fprintf('[2/7] Running Static Attitude Estimators (TRIAD & QUEST)...\n');
t_mod = tic;
st = adcs_static_estimators(cfg, p1, p2, p4, p5, env);
fprintf('      Completed in %.2f s (TRIAD = %.3f deg, QUEST = %.3f deg).\n', ...
    toc(t_mod), st.triad_rms_deg, st.quest_rms_deg);

%% 3. 9-State Multiplicative EKF (MEKF)
fprintf('[3/7] Running 9-State MEKF (Attitude + Gyro Bias + Online Mag Bias)...\n');
t_mod = tic;
mekf = adcs_mekf_estimator(cfg, p1, p2, p4, p5, env);
fprintf('      Completed in %.2f s (SS RMS = %.3f deg, Eclipse RMS = %.3f deg).\n', ...
    toc(t_mod), mekf.rms_att_ss_deg, mekf.rms_att_ecl_deg);

%% 4. Fault Detection, Isolation & Fault-Tolerant MEKF (FDI)
fprintf('[4/7] Running FDI & Fault-Tolerant MEKF (3 Injected Mag Faults)...\n');
t_mod = tic;
fdi = adcs_fdi_fault_tolerant(cfg, p1, p2, p4, p5, env);
fprintf('      Completed in %.2f s (TPR = %.1f%%, FPR = %.2f%%, FDI RMS = %.3f deg).\n', ...
    toc(t_mod), fdi.tpr_pct, fdi.fpr_pct, fdi.ft_rms_fault_deg);

%% 5. Closed-Loop Active Control (B-Dot Detumbling + RW/MTQ Nadir Pointing)
fprintf('[5/7] Running Closed-Loop Active ADCS Control (B-Dot + Nadir Pointing)...\n');
t_mod = tic;
ctrl = adcs_active_control(cfg, p4, env);
fprintf('      Completed in %.2f s (Detumble = %.3f deg/s, Nadir SS = %.4f deg).\n', ...
    toc(t_mod), ctrl.detumble_final_rate_deg_s, ctrl.nadir_ss_err_deg);

%% 6. Quantitative Verification Scorecard & Save Suite Results
fprintf('[6/7] Running Quantitative Suite Verification...\n');
report = adcs_verify_suite(cfg, env, st, mekf, fdi, ctrl);

suite_mat_file = fullfile(params.results_dir, 'adcs_suite_results.mat');
save(suite_mat_file, 'params', 'cfg', 'env', 'st', 'mekf', 'fdi', 'ctrl', 'report', '-v7.3');
fprintf('Saved Full ADCS Suite dataset to:\n  %s\n', suite_mat_file);

%% 7. Generate Publication Figures (5 PNGs) & 3D Mission Control Simulator
fprintf('[7/7] Generating 5 ADCS Suite PNG Figures and 3D Mission Control Media (MP4/GIF/PNG)...\n');
t_mod = tic;
fig_files = adcs_plot_suite(cfg, p1, p4, p5, env, st, mekf, fdi, ctrl, true);
anim_info = adcs_animate_3d(cfg, p2, p4, env, mekf, ctrl, true, true);
fprintf('      Visualization completed in %.2f s (%d suite PNGs + 2 3D PNGs + %d-frame GIF + %d-frame MP4).\n', ...
    toc(t_mod), numel(fig_files.pngs), anim_info.num_frames_gif, anim_info.num_frames_mp4);
fprintf('      3D Outputs:\n');
fprintf('        GIF        : %s\n', anim_info.gif_path);
fprintf('        MP4        : %s\n', anim_info.mp4_path);
fprintf('        Snapshot 1 : %s\n', anim_info.snapshot_path);
fprintf('        Snapshot 2 : %s\n', anim_info.snapshot_ctrl_path);

fprintf('\n==========================================================================\n');
fprintf('  FULL ADCS SUITE COMPLETED IN %.2f SECONDS  |  STATUS: %s\n', ...
    toc(suite_tic), ternary_status(report.all_passed));
fprintf('==========================================================================\n');

function s = ternary_status(ok)
    if ok
        s = 'ALL PASS';
    else
        s = 'CHECK FAILURES';
    end
end
