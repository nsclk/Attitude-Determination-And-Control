%% ========================================================================
%  LEO Satellite Attitude Dynamics & Magnetometer Simulation Project
%  Unified Implementation of Problems I - V
% =========================================================================
%  Pipeline:
%    Problem 1: Euler angles (phi, theta, psi), angular velocities (wx, wy, wz), DCM A(k)
%    Problem 2: Unit quaternions (q1..q4) and quaternion rates (q1_dot..q4_dot)
%    Problem 3: Modified Rodrigues Parameters (p1, p2, p3)
%    Problem 4: Earth magnetic field vector H(t) & direction cosines H_o(t) (Dipole)
%    Problem 5: 3-axis magnetometer measurements (Bm & Bm* in DC and uT)
%
%  To run with a different student sequence number n, change n_student below.
% =========================================================================

clear; clc; close all;

project_root = fileparts(mfilename('fullpath'));
addpath(fullfile(project_root, 'src'));

%% 1. Load Project Configuration
n_student = 6;  % Optimal default (change to your student sequence number if needed)
params = config_params(n_student);

if ~exist(params.results_dir, 'dir')
    mkdir(params.results_dir);
end

fprintf('Running LEO Satellite Attitude & Magnetometer Simulation (n = %d)...\n', params.n);
tic;

%% 2. Execute Coupled Simulation Pipeline (Problem 1 -> Problem 5)
p1 = sim_p1_attitude_dynamics(params);
p2 = sim_p2_quaternions(params, p1);
p3 = sim_p3_mrp(params, p2);
p4 = sim_p4_magnetic_field(params);
p5 = sim_p5_magnetometer(params, p1, p4);

sim_time = toc;
fprintf('Simulation core completed in %.3f seconds (%d iterations, dt = %.1f s).\n', ...
    sim_time, params.N, params.dt);

%% 3. Run Mathematical & Physical Invariant Verification
report = verify_simulation(params, p1, p2, p3, p4, p5);

%% 4. Save All Simulation Data (.mat)
mat_file = fullfile(params.results_dir, 'simulation_results.mat');
save(mat_file, 'params', 'p1', 'p2', 'p3', 'p4', 'p5', 'report', '-v7.3');
fprintf('Saved simulation dataset to:\n  %s\n', mat_file);

%% 5. Generate All 35 Individual PNG Figures + 5 Live Summary Figures
fprintf('Generating 35 individual PNG figures and 5 summary figures...\n');
tic;
open_summary_windows = true;
fig_files = plot_all_results(params, p1, p2, p3, p4, p5, open_summary_windows);
fprintf('Figure generation completed in %.2f seconds.\n', toc);
