function sil = run_codegen_and_sil(acfg, slx_info)
% RUN_CODEGEN_AND_SIL Generates standalone malloc-free ANSI C99 flight
% software from advanced_adcs/fsw_adcs_step.m using MATLAB Coder /
% Embedded Coder, compiles a native C99 SIL runner, and performs a
% 2000-step closed-loop Software-in-the-Loop (SIL) bit-level verification
% and real-time benchmark against MATLAB.
%
% Inputs:
%   acfg     - Phase 3 configuration struct from adv_config
%   slx_info - Closed-loop Simulink result struct from build_adcs_simulink
%
% Output:
%   sil - Struct with codegen audit metrics, malloc count, RAM footprint,
%         bit-level MATLAB vs C99 discrepancies, and real-time timing.

    p = acfg.base;
    emb_dir     = fullfile(p.project_root, 'embedded');
    codegen_dir = fullfile(emb_dir, 'codegen');
    adv_dir     = fullfile(p.project_root, 'advanced_adcs');

    if ~exist(emb_dir, 'dir')
        mkdir(emb_dir);
    end
    if isempty(which('fsw_adcs_step')) && exist(adv_dir, 'dir')
        addpath(adv_dir);
    end

    %% 1. Configure MATLAB Coder / Embedded Coder (Strict Malloc-Free ANSI C99)
    has_ecoder = logical(license('test', 'RTW_Embedded_Coder')) && ...
                 ~isempty(ver('embeddedcoder'));
    if has_ecoder
        try
            cfg_c = coder.config('lib', 'ecoder', true);
        catch
            cfg_c = coder.config('lib');
        end
    else
        cfg_c = coder.config('lib');
    end

    cfg_c.TargetLang              = 'C';
    cfg_c.TargetLangStandard      = 'C99 (ISO)';
    cfg_c.DynamicMemoryAllocation = 'Off';
    cfg_c.GenerateReport          = false;
    cfg_c.GenCodeOnly             = true;
    cfg_c.SupportNonFinite        = true;
    if isprop(cfg_c, 'GenerateExampleMain')
        cfg_c.GenerateExampleMain = 'DoNotGenerate';
    end
    if isprop(cfg_c, 'MATLABSourceComments')
        cfg_c.MATLABSourceComments = false;
    end

    % Clean previous generated C artifacts to ensure fresh audit
    if exist(codegen_dir, 'dir')
        rmdir(codegen_dir, 's');
    end
    mkdir(codegen_dir);

    % Exact 32 fixed-size double prototype arguments for fsw_adcs_step
    sample_args = { ...
        0.0, 0.1, ...                                               % t_s, dt
        zeros(4, 1), zeros(3, 1), zeros(3, 1), zeros(9, 9), ...     % q_prev, bg_prev, bm_prev, P_prev
        zeros(3, 1), zeros(3, 1), ...                               % B_meas_uT, H_orb_uT
        zeros(3, 1), zeros(3, 1), 0.0, ...                          % sun_meas, sun_orb, sun_valid
        zeros(4, 1), 0.0, ...                                       % q_st_meas, st_valid
        zeros(3, 1), zeros(3, 1), ...                               % w_gyro_meas, h_rw_meas
        0.0, ...                                                    % mode_cmd
        zeros(3, 1), 0.0, 0.0, ...                                  % J_diag, w_orbit, t_switch_s
        0.0, 0.0, 0.0, 0.0, ...                                     % sigma_m, sun, st_xy, st_z
        0.0, 0.0, ...                                               % fdi_z_thresh, fdi_r_inflate
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};                         % bdot, kp, kd, dump, rw_T, rw_h, mtq_m

    codegen('-config', cfg_c, '-d', codegen_dir, 'fsw_adcs_step', '-args', sample_args);

    %% 2. Audit Generated ANSI C99 Codebase (Files, LOC, Malloc-Free, Static RAM)
    c_dir_list = dir(fullfile(codegen_dir, '*.c'));
    h_dir_list = dir(fullfile(codegen_dir, '*.h'));
    all_src    = [c_dir_list; h_dir_list];

    c_files      = sort({all_src.name});
    total_loc    = 0;
    malloc_count = 0;

    for i = 1:numel(all_src)
        fpath = fullfile(codegen_dir, all_src(i).name);
        txt   = fileread(fpath);
        lines = regexp(txt, '\r\n|\r|\n', 'split');
        total_loc = total_loc + numel(lines);

        % Strip C block & line comments before scanning for heap allocators
        txt_code = regexprep(txt, '/\*[\s\S]*?\*/', ' ');
        txt_code = regexprep(txt_code, '//[^\r\n]*', ' ');
        hits     = regexp(txt_code, '\<(malloc|calloc|realloc|free)\s*\(', 'match');
        malloc_count = malloc_count + numel(hits);
    end

    % Static RAM footprint: inputs (136 doubles) + outputs (103 doubles)
    % includes persistent state (q[4], bg[3], bm[3], P[81] = 91 doubles = 728 B)
    n_in_doubles       = 136;
    n_out_doubles      = 103;
    static_state_bytes = (n_in_doubles + n_out_doubles) * 8;

    %% 3. Build Closed-Loop SIL Verification Trajectory (acfg.sil_steps = 2000)
    % Anchored directly to slx_info around the B-dot -> Nadir switch (t = 1700..1900 s),
    % exercising Mode 1 B-dot, Mode 2 Nadir PD+RW+MTQ, Star Tracker, Sun sensor +
    % eclipse dropout, and per-axis FDI magnetometer fault isolation on all 3 axes.
    sil_steps = acfg.sil_steps;
    dt        = p.dt;
    J_diag    = [p.Jx; p.Jy; p.Jz];
    invJ_diag = 1.0 ./ J_diag;
    w_orbit   = p.w0;
    t_switch  = 1800.0;

    % Seed closed-loop SIL initial state from Simulink trajectory at t = 1700 s
    t_start = 1700.0;
    if nargin >= 2 && isstruct(slx_info) && isfield(slx_info, 't') && ~isempty(slx_info.t)
        [~, k0] = min(abs(slx_info.t - t_start));
        q_true_k = slx_info.q_true(:, k0);
        w_true_k = slx_info.w_bi_true(:, k0);
        h_rw_k   = slx_info.h_rw(:, k0);
        q_est_k  = slx_info.q_hat(:, k0);
        bm_est_k = slx_info.bm_hat(:, k0);
        t_start  = slx_info.t(k0);
    else
        q_true_k = [0.85; 0.35; -0.25; 0.30];
        q_true_k = q_true_k / norm(q_true_k);
        w_true_k = [0.005; -0.004; 0.003];
        h_rw_k   = zeros(3, 1);
        q_est_k  = q_true_k;
        bm_est_k = p.b(:);
    end
    bg_est_k = acfg.gyro_bias_init(:);
    P_est_k  = diag([ ...
        repmat(deg2rad(1.0)^2, 1, 3), ...
        repmat((5.0e-4)^2, 1, 3), ...
        repmat(0.5^2, 1, 3)]);

    rng(acfg.rng_seed + 909, 'twister');

    in_frames  = zeros(n_in_doubles,  sil_steps);
    mat_frames = zeros(n_out_doubles, sil_steps);

    % Orbit magnetic field & Sun vector constants for self-contained SIL replay
    B0_uT = (p.Me / (p.r0^3)) * p.T_to_uT;
    c_ep  = cos(p.eps_rad); s_ep  = sin(p.eps_rad);
    c_inc = cos(p.inc_rad); s_inc = sin(p.inc_rad);
    raan  = deg2rad(acfg.raan_deg);
    cO    = cos(raan);      sO    = sin(raan);
    s_eci = acfg.sun_eci(:);

    st_sig_xy = acfg.st_sigma_xy_rad;
    st_sig_z  = acfg.st_sigma_z_rad;
    b_mag_true = p.b(:);
    bg_true    = acfg.gyro_bias_init(:);

    for k = 1:sil_steps
        t_s = t_start + (k - 1) * dt;

        % Dipole field in Orbit frame [uT]
        c_w0 = cos(w_orbit * t_s); s_w0 = sin(w_orbit * t_s);
        c_we = cos(p.we * t_s);    s_we = sin(p.we * t_s);
        ct   = c_ep * s_inc - s_ep * c_inc * c_we;
        H_orb_uT = [ B0_uT * (c_w0 * ct - s_w0 * s_ep * s_we); ...
                    -B0_uT * (c_ep * c_inc + s_ep * s_inc * c_we); ...
                     2.0 * B0_uT * (s_w0 * ct + c_w0 * s_ep * s_we)];

        % Sun unit vector in Orbit frame
        r_hat = [cO * c_w0 - sO * c_inc * s_w0; ...
                 sO * c_w0 + cO * c_inc * s_w0; ...
                 s_inc * s_w0];
        v_hat = [-cO * s_w0 - sO * c_inc * c_w0; ...
                 -sO * s_w0 + cO * c_inc * c_w0; ...
                  s_inc * c_w0];
        h_hat = [sO * s_inc; -cO * s_inc; c_inc];
        sun_orb = [dot(v_hat, s_eci); dot(-h_hat, s_eci); dot(-r_hat, s_eci)];
        sun_orb = sun_orb / max(norm(sun_orb), 1e-12);

        A_true = quat_to_dcm(q_true_k);

        % Biased + noisy magnetometer with multi-axis FDI fault windows
        B_meas_uT = A_true * H_orb_uT + b_mag_true + p.sigma_m * randn(3, 1);
        if (t_s >= 1725.0) && (t_s <= 1745.0)
            B_meas_uT(1) = B_meas_uT(1) + 25.0; % X-axis FDI step
        elseif (t_s >= 1750.0) && (t_s <= 1758.0)
            B_meas_uT(2) = B_meas_uT(2) - 25.0; % Y-axis FDI step
        elseif (t_s >= 1840.0) && (t_s <= 1850.0)
            B_meas_uT(3) = B_meas_uT(3) + 25.0; % Z-axis FDI step in Phase B
        end

        % MEMS gyroscope measurement
        w_gyro_meas = w_true_k + bg_true + acfg.gyro_sigma_arw * randn(3, 1);

        % Sun sensor (1 Hz, with synthetic eclipse window 1860..1885 s)
        in_sun_sil = ~((t_s >= 1860.0) && (t_s <= 1885.0));
        if in_sun_sil && (mod(k - 1, acfg.mekf_sun_stride) == 0)
            sb = A_true * sun_orb;
            nv = acfg.sun_sigma_rad * randn(3, 1);
            sb_n = sb + cross(nv, sb);
            sun_meas  = sb_n / norm(sb_n);
            sun_valid = 1.0;
        else
            sun_meas  = [1.0; 0.0; 0.0];
            sun_valid = 0.0;
        end

        % Star Tracker (2 Hz when rate & boresight clear)
        b_orb     = A_true' * acfg.st_boresight_b(:);
        sun_ang   = rad2deg(acos(max(-1.0, min(1.0, dot(b_orb, sun_orb)))));
        nadir_ang = rad2deg(acos(max(-1.0, min(1.0, b_orb(3)))));
        rate_dps  = rad2deg(norm(w_true_k));
        st_clear  = (sun_ang >= acfg.st_sun_koz_deg) && ...
                    (nadir_ang >= acfg.st_earth_excl_deg) && ...
                    (rate_dps <= acfg.st_rate_max_deg_s);
        if st_clear && (mod(k - 1, acfg.st_stride) == 0)
            st_noise = [st_sig_xy * randn(2, 1); st_sig_z * randn(1, 1)];
            q_st_meas = quat_mul(q_true_k, rotvec_to_quat(st_noise));
            q_st_meas = q_st_meas / norm(q_st_meas);
            st_valid  = 1.0;
        else
            q_st_meas = [1.0; 0.0; 0.0; 0.0];
            st_valid  = 0.0;
        end

        % Pack exact 136-double input frame for C99 SIL binary stream
        in_frames(:, k) = [ ...
            t_s; dt; ...
            q_est_k(:); bg_est_k(:); bm_est_k(:); P_est_k(:); ...
            B_meas_uT(:); H_orb_uT(:); ...
            sun_meas(:); sun_orb(:); sun_valid; ...
            q_st_meas(:); st_valid; ...
            w_gyro_meas(:); h_rw_k(:); ...
            0.0; ...
            J_diag(:); w_orbit; t_switch; ...
            p.sigma_m; acfg.sun_sigma_rad; st_sig_xy; st_sig_z; ...
            acfg.fdi_axis_z_thresh; acfg.fdi_r_inflate; ...
            acfg.bdot_gain; acfg.pd_kp; acfg.pd_kd; acfg.dump_gain; ...
            acfg.rw_T_max; acfg.rw_h_max; acfg.mtq_m_max];

        % Execute reference MATLAB fsw_adcs_step
        [q_hat, bg_hat, bm_hat, P_next, fsw_mode, T_rw_cmd, m_mtq_cmd, ...
         nis_mag, fault_flags, att_err_cov_deg] = fsw_adcs_step( ...
            t_s, dt, ...
            q_est_k, bg_est_k, bm_est_k, P_est_k, ...
            B_meas_uT, H_orb_uT, ...
            sun_meas, sun_orb, sun_valid, ...
            q_st_meas, st_valid, ...
            w_gyro_meas, h_rw_k, ...
            0.0, ...
            J_diag, w_orbit, t_switch, ...
            p.sigma_m, acfg.sun_sigma_rad, st_sig_xy, st_sig_z, ...
            acfg.fdi_axis_z_thresh, acfg.fdi_r_inflate, ...
            acfg.bdot_gain, acfg.pd_kp, acfg.pd_kd, acfg.dump_gain, ...
            acfg.rw_T_max, acfg.rw_h_max, acfg.mtq_m_max);

        mat_frames(:, k) = [ ...
            q_hat(:); bg_hat(:); bm_hat(:); P_next(:); ...
            fsw_mode; T_rw_cmd(:); m_mtq_cmd(:); ...
            nis_mag; fault_flags(:); att_err_cov_deg];

        % Advance FSW state & closed-loop plant one RK4 step
        q_est_k  = q_hat;
        bg_est_k = bg_hat;
        bm_est_k = bm_hat;
        P_est_k  = P_next;

        B_b_T = A_true * (H_orb_uT * 1.0e-6);
        T_mtq = cross(m_mtq_cmd, B_b_T);
        [q_true_k, w_true_k, h_rw_k] = rk4_plant_step( ...
            q_true_k, w_true_k, h_rw_k, T_rw_cmd, T_mtq, ...
            J_diag, invJ_diag, w_orbit, acfg.rw_h_max, dt);
    end

    % Benchmark pure MATLAB fsw_adcs_step execution speed (warm JIT, zero plant overhead)
    n_mat_bench = 5;
    t_mat_tic = tic;
    for rep = 1:n_mat_bench
        for k = 1:sil_steps
            f = in_frames(:, k);
            [~, ~, ~, ~, ~, ~, ~, ~, ~, ~] = fsw_adcs_step( ...
                f(1), f(2), ...
                f(3:6), f(7:9), f(10:12), reshape(f(13:93), 9, 9), ...
                f(94:96), f(97:99), ...
                f(100:102), f(103:105), f(106), ...
                f(107:110), f(111), ...
                f(112:114), f(115:117), ...
                f(118), ...
                f(119:121), f(122), f(123), ...
                f(124), f(125), f(126), f(127), ...
                f(128), f(129), ...
                f(130), f(131), f(132), f(133), f(134), f(135), f(136));
        end
    end
    matlab_elapsed_s   = toc(t_mat_tic);
    matlab_us_per_step = (matlab_elapsed_s / (n_mat_bench * sil_steps)) * 1.0e6;

    %% 4. Export Binary SIL Inputs, Generate C99 Harness, Compile & Execute
    in_bin_path  = fullfile(emb_dir, 'sil_inputs.bin');
    out_bin_path = fullfile(emb_dir, 'sil_outputs.bin');
    harness_path = fullfile(emb_dir, 'sil_harness.c');
    runner_path  = fullfile(emb_dir, 'sil_runner');

    fid_in = fopen(in_bin_path, 'wb');
    if fid_in < 0
        error('run_codegen_and_sil:IOError', 'Failed to open %s for writing.', in_bin_path);
    end
    fwrite(fid_in, in_frames, 'double');
    fclose(fid_in);

    has_init_h = logical(exist(fullfile(codegen_dir, 'fsw_adcs_step_initialize.h'), 'file'));
    has_term_h = logical(exist(fullfile(codegen_dir, 'fsw_adcs_step_terminate.h'), 'file'));
    write_sil_harness_c(harness_path, sil_steps, has_init_h, has_term_h);

    % Build native macOS/POSIX C99 compile command with quoted paths (handles spaces)
    c_srcs_quoted = cell(1, numel(c_dir_list));
    for i = 1:numel(c_dir_list)
        c_srcs_quoted{i} = ['"' fullfile(codegen_dir, c_dir_list(i).name) '"'];
    end
    matlab_inc  = fullfile(matlabroot, 'extern', 'include');
    compile_cmd = sprintf('cc -O2 -std=c99 -I"%s" -I"%s" "%s" %s -lm -o "%s"', ...
        codegen_dir, matlab_inc, harness_path, strjoin(c_srcs_quoted, ' '), runner_path);

    [comp_status, comp_out] = system(compile_cmd);
    if comp_status ~= 0
        error('run_codegen_and_sil:CompileFailed', ...
            'C99 SIL compilation failed (status %d):\n%s\nCommand: %s', ...
            comp_status, comp_out, compile_cmd);
    end

    run_cmd = sprintf('"%s" "%s" "%s"', runner_path, in_bin_path, out_bin_path);
    [run_status, run_out] = system(run_cmd);
    if run_status ~= 0
        error('run_codegen_and_sil:RunFailed', ...
            'C99 SIL runner failed (status %d):\n%s', run_status, run_out);
    end

    % Parse wall-clock microseconds/step reported by C99 CLOCK_MONOTONIC timer
    tok = regexp(run_out, 'SIL_C_US_PER_STEP=([0-9eE\.\+\-]+)', 'tokens', 'once');
    if isempty(tok)
        error('run_codegen_and_sil:TimingParse', ...
            'Could not parse C99 SIL timing from output:\n%s', run_out);
    end
    c_us_per_step = str2double(tok{1});

    %% 5. Read C99 SIL Binary Outputs & Compute Bit-Level Verification Diffs
    fid_out = fopen(out_bin_path, 'rb');
    if fid_out < 0
        error('run_codegen_and_sil:IOError', 'Failed to open %s for reading.', out_bin_path);
    end
    c_frames = fread(fid_out, [n_out_doubles, sil_steps], 'double');
    fclose(fid_out);

    if ~isequal(size(c_frames), [n_out_doubles, sil_steps])
        error('run_codegen_and_sil:SizeMismatch', ...
            'Expected %dx%d C99 SIL outputs, got %dx%d.', ...
            n_out_doubles, sil_steps, size(c_frames, 1), size(c_frames, 2));
    end

    abs_diff         = abs(c_frames - mat_frames);
    max_q_diff       = max(max(abs_diff(1:4, :)));
    max_bm_diff      = max(max(abs_diff(8:10, :)));
    max_Trw_diff     = max(max(abs_diff(93:95, :)));
    max_mtq_diff     = max(max(abs_diff(96:98, :)));
    max_overall_diff = max(abs_diff(:));
    diff_trace       = max(abs_diff, [], 1);

    c_q_hat   = c_frames(1:4, :);
    mat_q_hat = mat_frames(1:4, :);

    budget_us  = acfg.cortex_m7_budget_ms * 1.0e3;
    speedup_x  = matlab_us_per_step / max(c_us_per_step, 1.0e-9);
    budget_pct = (c_us_per_step / budget_us) * 100.0;
    sil_passed = (malloc_count == 0) && (max_overall_diff < acfg.sil_tol);

    %% 6. Pack Output Struct
    sil.codegen_dir        = codegen_dir;
    sil.c_files            = c_files;
    sil.total_loc          = total_loc;
    sil.malloc_count       = malloc_count;
    sil.static_state_bytes = static_state_bytes;
    sil.sil_steps          = sil_steps;
    sil.max_q_diff         = max_q_diff;
    sil.max_bm_diff        = max_bm_diff;
    sil.max_Trw_diff       = max_Trw_diff;
    sil.max_mtq_diff       = max_mtq_diff;
    sil.max_overall_diff   = max_overall_diff;
    sil.c_us_per_step      = c_us_per_step;
    sil.matlab_us_per_step = matlab_us_per_step;
    sil.speedup_x          = speedup_x;
    sil.budget_pct         = budget_pct;
    sil.sil_passed         = sil_passed;
    sil.c_q_hat            = c_q_hat;
    sil.mat_q_hat          = mat_q_hat;
    sil.diff_trace         = diff_trace;
end

%% ========================================================================
%  LOCAL HELPER FUNCTIONS
% =========================================================================

function write_sil_harness_c(harness_path, sil_steps, has_init_h, has_term_h)
% WRITE_SIL_HARNESS_C Emits a zero-malloc, strict ANSI C99 SIL test runner
% that loads binary IEEE-754 inputs, executes fsw_adcs_step() in a timed
% CLOCK_MONOTONIC loop, and writes binary IEEE-754 outputs.

    lines = { ...
        '#define _POSIX_C_SOURCE 199309L', ...
        '#include <stdio.h>', ...
        '#include <time.h>', ...
        '#include "fsw_adcs_step.h"'};

    if has_init_h
        lines{end+1} = '#include "fsw_adcs_step_initialize.h"';
    end
    if has_term_h
        lines{end+1} = '#include "fsw_adcs_step_terminate.h"';
    end

    lines = [lines, { ...
        '', ...
        sprintf('#define SIL_STEPS %d', sil_steps), ...
        '#define IN_DOUBLES 136', ...
        '#define OUT_DOUBLES 103', ...
        '#define BENCH_REPS 20', ...
        '', ...
        'static double g_in[SIL_STEPS][IN_DOUBLES];', ...
        'static double g_out[SIL_STEPS][OUT_DOUBLES];', ...
        '', ...
        'static void run_step(const double *in, double *out) {', ...
        '    fsw_adcs_step(', ...
        '        in[0], in[1],', ...
        '        &in[2], &in[6], &in[9], &in[12],', ...
        '        &in[93], &in[96],', ...
        '        &in[99], &in[102], in[105],', ...
        '        &in[106], in[110],', ...
        '        &in[111], &in[114],', ...
        '        in[117],', ...
        '        &in[118], in[121], in[122],', ...
        '        in[123], in[124], in[125], in[126],', ...
        '        in[127], in[128],', ...
        '        in[129], in[130], in[131], in[132], in[133], in[134], in[135],', ...
        '        &out[0], &out[4], &out[7], &out[10],', ...
        '        &out[91], &out[92], &out[95],', ...
        '        &out[98], &out[99], &out[102]);', ...
        '}', ...
        '', ...
        'int main(int argc, char **argv) {', ...
        '    FILE *fin = NULL;', ...
        '    FILE *fout = NULL;', ...
        '    size_t n_expected = (size_t)SIL_STEPS * (size_t)IN_DOUBLES;', ...
        '    size_t n_read = 0;', ...
        '    size_t n_written = 0;', ...
        '    struct timespec t0, t1;', ...
        '    double elapsed_us = 0.0;', ...
        '    double us_per_step = 0.0;', ...
        '    int k = 0;', ...
        '    int rep = 0;', ...
        '', ...
        '    if (argc < 3) {', ...
        '        fprintf(stderr, "Usage: %s <inputs.bin> <outputs.bin>\\n", argv[0]);', ...
        '        return 1;', ...
        '    }', ...
        '', ...
        '    fin = fopen(argv[1], "rb");', ...
        '    if (!fin) {', ...
        '        fprintf(stderr, "Failed to open input file: %s\\n", argv[1]);', ...
        '        return 2;', ...
        '    }', ...
        '    n_read = fread(g_in, sizeof(double), n_expected, fin);', ...
        '    fclose(fin);', ...
        '    if (n_read != n_expected) {', ...
        '        fprintf(stderr, "Short read: got %zu, expected %zu doubles\\n", n_read, n_expected);', ...
        '        return 3;', ...
        '    }', ...
        ''}];

    if has_init_h
        lines{end+1} = '    fsw_adcs_step_initialize();';
    end

    lines = [lines, { ...
        '    /* Warmup pass (also captures exact step-by-step outputs) */', ...
        '    for (k = 0; k < SIL_STEPS; ++k) {', ...
        '        run_step(g_in[k], g_out[k]);', ...
        '    }', ...
        '', ...
        '    /* Timed benchmark passes (zero I/O inside timed region) */', ...
        '    clock_gettime(CLOCK_MONOTONIC, &t0);', ...
        '    for (rep = 0; rep < BENCH_REPS; ++rep) {', ...
        '        for (k = 0; k < SIL_STEPS; ++k) {', ...
        '            run_step(g_in[k], g_out[k]);', ...
        '        }', ...
        '    }', ...
        '    clock_gettime(CLOCK_MONOTONIC, &t1);', ...
        ''}];

    if has_term_h
        lines{end+1} = '    fsw_adcs_step_terminate();';
    end

    lines = [lines, { ...
        '    elapsed_us = (double)(t1.tv_sec - t0.tv_sec) * 1.0e6 +', ...
        '                 (double)(t1.tv_nsec - t0.tv_nsec) * 1.0e-3;', ...
        '    us_per_step = elapsed_us / ((double)BENCH_REPS * (double)SIL_STEPS);', ...
        '', ...
        '    fout = fopen(argv[2], "wb");', ...
        '    if (!fout) {', ...
        '        fprintf(stderr, "Failed to open output file: %s\\n", argv[2]);', ...
        '        return 4;', ...
        '    }', ...
        '    n_written = fwrite(g_out, sizeof(double), (size_t)SIL_STEPS * (size_t)OUT_DOUBLES, fout);', ...
        '    fclose(fout);', ...
        '    if (n_written != (size_t)SIL_STEPS * (size_t)OUT_DOUBLES) {', ...
        '        fprintf(stderr, "Short write to output file\\n");', ...
        '        return 5;', ...
        '    }', ...
        '', ...
        '    printf("SIL_C_US_PER_STEP=%.6f\\n", us_per_step);', ...
        '    return 0;', ...
        '}'}];

    fid = fopen(harness_path, 'w');
    if fid < 0
        error('run_codegen_and_sil:HarnessWrite', 'Cannot write %s.', harness_path);
    end
    fprintf(fid, '%s\n', strjoin(lines, newline));
    fclose(fid);
end

function [q_next, w_next, h_next] = rk4_plant_step( ...
        q, w, h, T_rw, T_mtq, J_vec, invJ_vec, w0, rw_h_max, dt)
    half_dt = 0.5 * dt;
    [k1q, k1w, k1h] = plant_rhs(q, w, h, T_rw, T_mtq, J_vec, invJ_vec, w0);
    [k2q, k2w, k2h] = plant_rhs(q + half_dt*k1q, w + half_dt*k1w, clamp3(h + half_dt*k1h, rw_h_max), T_rw, T_mtq, J_vec, invJ_vec, w0);
    [k3q, k3w, k3h] = plant_rhs(q + half_dt*k2q, w + half_dt*k2w, clamp3(h + half_dt*k2h, rw_h_max), T_rw, T_mtq, J_vec, invJ_vec, w0);
    [k4q, k4w, k4h] = plant_rhs(q + dt*k3q, w + dt*k3w, clamp3(h + dt*k3h, rw_h_max), T_rw, T_mtq, J_vec, invJ_vec, w0);

    q_next = q + (dt / 6.0) * (k1q + 2.0*k2q + 2.0*k3q + k4q);
    q_next = q_next / norm(q_next);
    w_next = w + (dt / 6.0) * (k1w + 2.0*k2w + 2.0*k3w + k4w);
    h_next = clamp3(h + (dt / 6.0) * (k1h + 2.0*k2h + 2.0*k3h + k4h), rw_h_max);
end

function [q_dot, w_dot, h_dot] = plant_rhs(q, w, h, T_rw, T_mtq, J_vec, invJ_vec, w0)
    qn = norm(q);
    q1 = q(1)/qn; q2 = q(2)/qn; q3 = q(3)/qn; q4 = q(4)/qn;
    a12 = 2.0 * (q2*q3 + q1*q4);
    a22 = q1*q1 - q2*q2 + q3*q3 - q4*q4;
    a32 = 2.0 * (q3*q4 - q1*q2);
    w_bo = [w(1) + w0*a12; w(2) + w0*a22; w(3) + w0*a32];
    q_dot = 0.5 * [-(q2*w_bo(1) + q3*w_bo(2) + q4*w_bo(3)); ...
                    q1*w_bo(1) + q3*w_bo(3) - q4*w_bo(2); ...
                    q1*w_bo(2) + q4*w_bo(1) - q2*w_bo(3); ...
                    q1*w_bo(3) + q2*w_bo(2) - q3*w_bo(1)];
    gyro = cross(w, J_vec .* w + h);
    w_dot = invJ_vec .* (T_mtq - T_rw - gyro);
    h_dot = T_rw;
end

function y = clamp3(x, lim)
    y = max(-lim, min(lim, x));
end

function A = quat_to_dcm(q)
    qn = norm(q);
    q1 = q(1)/qn; q2 = q(2)/qn; q3 = q(3)/qn; q4 = q(4)/qn;
    A = [q1*q1 + q2*q2 - q3*q3 - q4*q4, 2.0*(q2*q3 + q1*q4),           2.0*(q2*q4 - q1*q3); ...
         2.0*(q2*q3 - q1*q4),           q1*q1 - q2*q2 + q3*q3 - q4*q4, 2.0*(q3*q4 + q1*q2); ...
         2.0*(q2*q4 + q1*q3),           2.0*(q3*q4 - q1*q2),           q1*q1 - q2*q2 - q3*q3 + q4*q4];
end

function q = quat_mul(qa, qb)
    q = [qa(1)*qb(1) - qa(2)*qb(2) - qa(3)*qb(3) - qa(4)*qb(4); ...
         qa(1)*qb(2) + qa(2)*qb(1) + qa(3)*qb(4) - qa(4)*qb(3); ...
         qa(1)*qb(3) - qa(2)*qb(4) + qa(3)*qb(1) + qa(4)*qb(2); ...
         qa(1)*qb(4) + qa(2)*qb(3) - qa(3)*qb(2) + qa(4)*qb(1)];
end

function dq = rotvec_to_quat(dtheta)
    ang = norm(dtheta);
    if ang > 1.0e-8
        half_ang = 0.5 * ang;
        dq = [cos(half_ang); (sin(half_ang) / ang) * dtheta];
    else
        ang2 = ang * ang;
        dq = [1.0 - 0.125 * ang2; (0.5 - ang2 / 48.0) * dtheta];
    end
end
