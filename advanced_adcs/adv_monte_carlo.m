function mc = adv_monte_carlo(acfg, p4, env)
% ADV_MONTE_CARLO Executes an N = 100 parallel closed-loop Monte Carlo
% dispersion campaign (parfor with clean serial fallback) driving the exact
% flight software core fsw_adcs_step.m against a dispersed nonlinear 3D
% rigid-body + Reaction Wheel + Magnetorquer RK4 spacecraft plant.
%
% Dispersed Parameters (per run r = 1..N, deterministic seed mc_seed + r):
%   - Initial attitude q0        : Haar-uniform random on SO(3) (0..180 deg)
%   - Initial tumble rate ||w0|| : Uniform(3, 10) deg/s, random 3D direction
%   - Full 3x3 inertia J_true    : Diagonal +/-15%, off-diagonal +/-5% mean J
%                                  (verified strictly positive definite)
%   - Magnetometer bias & noise  : Nominal [3;5;6] uT & sigma_m each +/-30%
%   - MEMS Gyroscope bias        : Nominal gyro_bias_init +/-30% (+ RRW/ARW)
%   - Random magnetometer fault  : Random axis {1,2,3}, start U(600, 2800) s,
%                                  duration 200 s, +25 uT bias step jump
%
% Inputs:
%   acfg - Phase 3 configuration struct from adv_config
%   p4   - Problem 4 magnetic field struct
%   env  - Space environment struct from adcs_space_environment
%
% Output:
%   mc   - Struct containing 361-point fan histories, per-run scalar metrics,
%          pass/fail flags, summary statistics (mean/std/p95/p99/max/3-sigma),
%          and campaign wall-clock runtime.

    t_tic = tic;

    p = acfg.base;
    adv_dir = fullfile(p.project_root, 'advanced_adcs');
    if isempty(which('fsw_adcs_step')) && exist(adv_dir, 'dir')
        addpath(adv_dir);
    end

    num_runs = acfg.mc_runs;
    dt       = acfg.mc_dt;
    t_end    = acfg.mc_t_end;
    t_switch = acfg.mc_t_switch;
    if isfield(acfg, 'mc_t_ss_start')
        t_ss_start = acfg.mc_t_ss_start;
    else
        t_ss_start = t_switch + 400.0;
    end

    %% 1. Subsample Orbit Environment to MC Time Grid (dt = 0.2 s, 0..3600 s)
    step_ratio  = max(1, round(dt / p.dt));
    n_base_end  = round(t_end / p.dt) + 1;
    idx_mc      = 1:step_ratio:n_base_end;
    N_steps     = numel(idx_mc);

    H_orb_uT_mc = p4.H(:, idx_mc) * p.T_to_uT;          % 3 x N_steps [uT]
    sun_orb_mc  = env.sun_orb(:, idx_mc);               % 3 x N_steps [-]
    in_sun_mc   = logical(env.in_sunlight(idx_mc));     % 1 x N_steps

    fan_stride  = max(1, round(10.0 / dt));             % Every 10 s -> 361 pts
    fan_indices = 1:fan_stride:N_steps;
    n_fan       = numel(fan_indices);
    t_fan       = (fan_indices - 1) * dt;

    %% 2. Pack Immutable Constants Struct for Clean Broadcast to parfor Workers
    v_orb = p.w0 * p.r0;
    mc_const = struct();
    mc_const.mc_seed          = acfg.mc_seed;
    mc_const.dt               = dt;
    mc_const.N_steps          = N_steps;
    mc_const.t_switch         = t_switch;
    mc_const.t_ss_start       = t_ss_start;
    mc_const.fan_stride       = fan_stride;
    mc_const.n_fan            = n_fan;

    mc_const.J_nom            = [p.Jx; p.Jy; p.Jz];
    mc_const.w_orbit          = p.w0;
    mc_const.gg_coeff         = 3.0 * p.mu / (p.r0^3);
    mc_const.aero_force       = 0.5 * acfg.rho_atm * (v_orb^2) * acfg.C_D * acfg.sat_area;
    mc_const.srp_force        = acfg.P_sun * (1.0 + acfg.q_refl) * acfg.sat_area;
    mc_const.r_cp             = acfg.r_cp(:);
    mc_const.m_residual       = acfg.m_residual(:);

    mc_const.b_mag_nom        = p.b(:);
    mc_const.sigma_m_nom      = p.sigma_m;
    mc_const.bg_nom           = acfg.gyro_bias_init(:);
    mc_const.gyro_sigma_arw   = acfg.gyro_sigma_arw;
    mc_const.gyro_sigma_rrw   = acfg.gyro_sigma_rrw;
    mc_const.sun_sigma_rad    = acfg.sun_sigma_rad;
    mc_const.sun_stride_mc    = max(1, round(1.0 / dt));       % 1 Hz Sun sensor
    mc_const.st_stride_mc     = max(1, floor(0.5 / dt));       % ~2-2.5 Hz Star Tracker
    mc_const.st_boresight_b   = acfg.st_boresight_b(:);
    mc_const.st_sigma_xy_rad  = acfg.st_sigma_xy_rad;
    mc_const.st_sigma_z_rad   = acfg.st_sigma_z_rad;
    mc_const.st_sun_koz_deg   = acfg.st_sun_koz_deg;
    mc_const.st_earth_excl_deg = acfg.st_earth_excl_deg;
    mc_const.st_rate_max_deg_s = acfg.st_rate_max_deg_s;

    mc_const.mekf_P0_att_deg  = acfg.mekf_P0_att_deg;
    mc_const.mekf_P0_bg       = acfg.mekf_P0_bg;
    mc_const.mekf_P0_bm       = acfg.mekf_P0_bm;
    mc_const.fdi_z_thresh     = acfg.fdi_axis_z_thresh;
    mc_const.fdi_r_inflate    = acfg.fdi_r_inflate;
    mc_const.bdot_gain        = acfg.bdot_gain;
    mc_const.pd_kp            = acfg.pd_kp;
    mc_const.pd_kd            = acfg.pd_kd;
    mc_const.dump_gain        = acfg.dump_gain;
    mc_const.rw_T_max         = acfg.rw_T_max;
    mc_const.rw_h_max         = acfg.rw_h_max;
    mc_const.mtq_m_max        = acfg.mtq_m_max;

    mc_const.w_range_deg_s    = acfg.mc_w_range_deg_s;
    mc_const.J_diag_pct       = acfg.mc_J_diag_pct;
    mc_const.J_offdiag_pct    = acfg.mc_J_offdiag_pct;
    mc_const.sensor_pct       = acfg.mc_sensor_pct;
    mc_const.fault_window     = acfg.mc_fault_window;
    mc_const.fault_dur_s      = acfg.mc_fault_dur_s;
    mc_const.fault_mag_uT     = acfg.mc_fault_mag_uT;

    %% 3. Preallocate Output Arrays
    w_fan_deg_s    = zeros(num_runs, n_fan);
    nadir_fan_deg  = zeros(num_runs, n_fan);
    est_fan_deg    = zeros(num_runs, n_fan);

    detumble_rate  = zeros(1, num_runs);
    nadir_settle_s = zeros(1, num_runs);
    nadir_ss_err   = zeros(1, num_runs);
    est_ss_err     = zeros(1, num_runs);
    bm_err_uT      = zeros(1, num_runs);
    max_h_rw_mNms  = zeros(1, num_runs);
    fdi_delay_s    = zeros(1, num_runs);
    run_passed     = false(1, num_runs);

    %% 4. Launch Parallel Pool (Graceful Serial Fallback if Unavailable)
    use_parfor = false;
    if logical(license('test', 'Distrib_Computing_Toolbox')) && ~isempty(ver('parallel'))
        try
            pool = gcp('nocreate');
            if isempty(pool)
                pool = parpool('local');
            end
            use_parfor = ~isempty(pool);
        catch
            use_parfor = false;
        end
    end

    if use_parfor
        parfor r = 1:num_runs
            res = run_single_mc(r, mc_const, H_orb_uT_mc, sun_orb_mc, in_sun_mc);
            w_fan_deg_s(r, :)   = res.w_fan;
            nadir_fan_deg(r, :) = res.nadir_fan;
            est_fan_deg(r, :)   = res.est_fan;
            detumble_rate(r)    = res.detumble_rate_deg_s;
            nadir_settle_s(r)   = res.nadir_settle_s;
            nadir_ss_err(r)     = res.nadir_ss_err_deg;
            est_ss_err(r)       = res.est_ss_err_deg;
            bm_err_uT(r)        = res.bm_final_err_uT;
            max_h_rw_mNms(r)    = res.max_h_rw_mNms;
            fdi_delay_s(r)      = res.fdi_detect_delay_s;
            run_passed(r)       = res.run_passed;
        end
    else
        for r = 1:num_runs
            res = run_single_mc(r, mc_const, H_orb_uT_mc, sun_orb_mc, in_sun_mc);
            w_fan_deg_s(r, :)   = res.w_fan;
            nadir_fan_deg(r, :) = res.nadir_fan;
            est_fan_deg(r, :)   = res.est_fan;
            detumble_rate(r)    = res.detumble_rate_deg_s;
            nadir_settle_s(r)   = res.nadir_settle_s;
            nadir_ss_err(r)     = res.nadir_ss_err_deg;
            est_ss_err(r)       = res.est_ss_err_deg;
            bm_err_uT(r)        = res.bm_final_err_uT;
            max_h_rw_mNms(r)    = res.max_h_rw_mNms;
            fdi_delay_s(r)      = res.fdi_detect_delay_s;
            run_passed(r)       = res.run_passed;
        end
    end

    runtime_s     = toc(t_tic);
    pass_rate_pct = 100.0 * mean(double(run_passed));

    %% 5. Compute Summary Statistics (mean, std, p95, p99, max, 3-sigma)
    stats = struct();
    stats.detumble_rate  = summarize_metric(detumble_rate);
    stats.nadir_settle_s = summarize_metric(nadir_settle_s);
    stats.nadir_ss_err   = summarize_metric(nadir_ss_err);
    stats.est_ss_err     = summarize_metric(est_ss_err);
    stats.bm_err_uT      = summarize_metric(bm_err_uT);
    stats.max_h_rw_mNms  = summarize_metric(max_h_rw_mNms);
    stats.fdi_delay_s    = summarize_metric(fdi_delay_s);
    stats.pass_rate_pct  = pass_rate_pct;

    %% 6. Pack Output Struct
    mc.num_runs       = num_runs;
    mc.t_fan          = t_fan;
    mc.w_fan_deg_s    = w_fan_deg_s;
    mc.nadir_fan_deg  = nadir_fan_deg;
    mc.est_fan_deg    = est_fan_deg;
    mc.detumble_rate  = detumble_rate;
    mc.nadir_settle_s = nadir_settle_s;
    mc.nadir_ss_err   = nadir_ss_err;
    mc.est_ss_err     = est_ss_err;
    mc.bm_err_uT      = bm_err_uT;
    mc.max_h_rw_mNms  = max_h_rw_mNms;
    mc.fdi_delay_s    = fdi_delay_s;
    mc.run_passed     = run_passed;
    mc.pass_rate_pct  = pass_rate_pct;
    mc.stats          = stats;
    mc.runtime_s      = runtime_s;
end

%% ========================================================================
%  SINGLE MONTE CARLO RUN KERNEL (PURE & DETERMINISTIC PER WORKER)
% =========================================================================

function res = run_single_mc(r, c, H_orb_uT_mc, sun_orb_mc, in_sun_mc)
% RUN_SINGLE_MC Runs one dispersed 3600 s closed-loop ADCS simulation.
    rng(c.mc_seed + r, 'twister');

    dt       = c.dt;
    N_steps  = c.N_steps;
    t_switch = c.t_switch;
    t_ss     = c.t_ss_start;
    RAD2DEG  = 180.0 / pi;

    %% 1. Draw Dispersed Physical, Initial, Sensor & Fault Parameters
    % Haar-uniform random initial quaternion on SO(3) (0..180 deg)
    q_raw = randn(4, 1);
    q_true = q_raw / norm(q_raw);
    if q_true(1) < 0.0
        q_true = -q_true;
    end

    % Uniform random tumbling speed [3, 10] deg/s in random 3D direction
    w_dir = randn(3, 1);
    w_dir = w_dir / max(norm(w_dir), 1e-12);
    w_mag_dps = c.w_range_deg_s(1) + (c.w_range_deg_s(2) - c.w_range_deg_s(1)) * rand();
    w_true = deg2rad(w_mag_dps) * w_dir;
    h_rw   = zeros(3, 1);

    % Full 3x3 dispersed inertia tensor J_true (verified positive definite)
    J_nom  = c.J_nom;
    J_mean = mean(J_nom);
    J_true = diag(J_nom);
    for attempt = 1:20
        J_diag_d = J_nom .* (1.0 + c.J_diag_pct * (2.0 * rand(3, 1) - 1.0));
        off_d    = c.J_offdiag_pct * J_mean * (2.0 * rand(3, 1) - 1.0);
        J_cand   = [J_diag_d(1), off_d(1),    off_d(2); ...
                    off_d(1),    J_diag_d(2), off_d(3); ...
                    off_d(2),    off_d(3),    J_diag_d(3)];
        if min(eig(J_cand)) > 0.5 * min(J_nom)
            J_true = J_cand;
            break;
        end
    end
    invJ_true = J_true \ eye(3);

    % Dispersed sensor biases & noise (+/-30%)
    b_mag_true   = c.b_mag_nom .* (1.0 + c.sensor_pct * (2.0 * rand(3, 1) - 1.0));
    sigma_m_true = c.sigma_m_nom * (1.0 + c.sensor_pct * (2.0 * rand() - 1.0));
    bg_true      = c.bg_nom .* (1.0 + c.sensor_pct * (2.0 * rand(3, 1) - 1.0));

    % Random magnetometer fault (axis in {1,2,3}, start in [600, 2800] s)
    fault_axis    = randi(3);
    t_fault_start = c.fault_window(1) + (c.fault_window(2) - c.fault_window(1)) * rand();
    t_fault_end   = t_fault_start + c.fault_dur_s;
    fault_mag     = c.fault_mag_uT;

    %% 2. Initialize Flight Software MEKF State (20 deg Random Initial Error)
    err_dir = randn(3, 1);
    err_dir = err_dir / max(norm(err_dir), 1e-12);
    q_hat   = quat_mul(q_true, rotvec_to_quat(deg2rad(20.0) * err_dir));
    q_hat   = q_hat / norm(q_hat);
    bg_hat  = zeros(3, 1);
    bm_hat  = zeros(3, 1);
    P_est   = diag([ ...
        repmat(deg2rad(c.mekf_P0_att_deg)^2, 1, 3), ...
        repmat(c.mekf_P0_bg^2, 1, 3), ...
        repmat(c.mekf_P0_bm^2, 1, 3)]);

    %% 3. Closed-Loop Simulation Loop (dt = 0.2 s, 0..3600 s)
    w_fan     = zeros(1, c.n_fan);
    nadir_fan = zeros(1, c.n_fan);
    est_fan   = zeros(1, c.n_fan);
    fan_ptr   = 1;

    idx_switch     = round(t_switch / dt) + 1;
    detumble_rate  = NaN;
    last_above_1d  = -1.0;
    ss_nadir_sq    = 0.0;
    ss_est_sq      = 0.0;
    ss_count       = 0;
    max_h_abs      = 0.0;
    fdi_detected   = false;
    fdi_delay      = NaN;

    rrw_step = c.gyro_sigma_rrw * sqrt(dt);
    half_dt  = 0.5 * dt;
    sixth_dt = dt / 6.0;

    for k = 1:N_steps
        t_s     = (k - 1) * dt;
        H_uT_k  = H_orb_uT_mc(:, k);
        sun_o_k = sun_orb_mc(:, k);
        sunlit  = in_sun_mc(k);

        A_true = quat_to_dcm(q_true);

        % --- Sensor Suite ---
        B_meas_uT = A_true * H_uT_k + b_mag_true + sigma_m_true * randn(3, 1);
        if (t_s >= t_fault_start) && (t_s <= t_fault_end)
            B_meas_uT(fault_axis) = B_meas_uT(fault_axis) + fault_mag;
        end

        w_gyro_meas = w_true + bg_true + c.gyro_sigma_arw * randn(3, 1);

        if sunlit && (k == 1 || mod(k - 1, c.sun_stride_mc) == 0)
            sb   = A_true * sun_o_k;
            nv   = c.sun_sigma_rad * randn(3, 1);
            sb_n = sb + cross3(nv, sb);
            sun_meas  = sb_n / max(norm(sb_n), 1e-12);
            sun_valid = 1.0;
        else
            sun_meas  = [1.0; 0.0; 0.0];
            sun_valid = 0.0;
        end

        % -Z_B Zenith Star Tracker with Sun, Earth & Rate blinding
        b_orb     = A_true' * c.st_boresight_b;
        sun_ang   = RAD2DEG * acos(max(-1.0, min(1.0, dot(b_orb, sun_o_k))));
        nadir_ang = RAD2DEG * acos(max(-1.0, min(1.0, b_orb(3))));
        w_dps     = RAD2DEG * sqrt(w_true(1)^2 + w_true(2)^2 + w_true(3)^2);
        st_clear  = (sun_ang >= c.st_sun_koz_deg) && ...
                    (nadir_ang >= c.st_earth_excl_deg) && ...
                    (w_dps <= c.st_rate_max_deg_s);

        if st_clear && (mod(k - 1, c.st_stride_mc) == 0)
            st_noise  = [c.st_sigma_xy_rad * randn(2, 1); c.st_sigma_z_rad * randn(1, 1)];
            q_st_meas = quat_mul(q_true, rotvec_to_quat(st_noise));
            q_st_meas = q_st_meas / norm(q_st_meas);
            st_valid  = 1.0;
        else
            q_st_meas = [1.0; 0.0; 0.0; 0.0];
            st_valid  = 0.0;
        end

        % --- Exact Flight Software Core (fsw_adcs_step) ---
        [q_hat, bg_hat, bm_hat, P_est, ~, T_rw_cmd, m_mtq_cmd, ...
         ~, fault_flags, ~] = fsw_adcs_step( ...
            t_s, dt, ...
            q_hat, bg_hat, bm_hat, P_est, ...
            B_meas_uT, H_uT_k, ...
            sun_meas, sun_o_k, sun_valid, ...
            q_st_meas, st_valid, ...
            w_gyro_meas, h_rw, ...
            0.0, ...
            J_nom, c.w_orbit, t_switch, ...
            c.sigma_m_nom, c.sun_sigma_rad, c.st_sigma_xy_rad, c.st_sigma_z_rad, ...
            c.fdi_z_thresh, c.fdi_r_inflate, ...
            c.bdot_gain, c.pd_kp, c.pd_kd, c.dump_gain, ...
            c.rw_T_max, c.rw_h_max, c.mtq_m_max);

        % --- Telemetry & Metric Accumulation ---
        nadir_err_k = RAD2DEG * 2.0 * atan2(sqrt(q_true(2)^2 + q_true(3)^2 + q_true(4)^2), abs(q_true(1)));
        est_err_k   = quat_err_deg(q_hat, q_true);

        if mod(k - 1, c.fan_stride) == 0 && fan_ptr <= c.n_fan
            w_fan(fan_ptr)     = w_dps;
            nadir_fan(fan_ptr) = nadir_err_k;
            est_fan(fan_ptr)   = est_err_k;
            fan_ptr            = fan_ptr + 1;
        end

        if k == idx_switch
            detumble_rate = w_dps;
        end
        if (t_s >= t_switch - 1e-9) && (nadir_err_k >= 1.0)
            last_above_1d = t_s;
        end
        if t_s >= t_ss - 1e-9
            ss_nadir_sq = ss_nadir_sq + nadir_err_k * nadir_err_k;
            ss_est_sq   = ss_est_sq + est_err_k * est_err_k;
            ss_count    = ss_count + 1;
        end

        h_pk = max(abs(h_rw));
        if h_pk > max_h_abs
            max_h_abs = h_pk;
        end

        if (~fdi_detected) && (t_s >= t_fault_start) && (t_s <= t_fault_end) && ...
           (fault_flags(fault_axis) > 0.5)
            fdi_detected = true;
            fdi_delay    = t_s - t_fault_start;
        end

        % --- Advance Dispersed Nonlinear Plant (4-Stage RK4) ---
        if k < N_steps
            % Enforce RW torque & momentum-stop saturation
            T_rw_act = max(-c.rw_T_max, min(c.rw_T_max, T_rw_cmd));
            for ax = 1:3
                if (h_rw(ax) >= c.rw_h_max && T_rw_act(ax) > 0.0) || ...
                   (h_rw(ax) <= -c.rw_h_max && T_rw_act(ax) < 0.0)
                    T_rw_act(ax) = 0.0;
                end
            end
            m_sat = max(-c.mtq_m_max, min(c.mtq_m_max, m_mtq_cmd));
            H_T_k = H_uT_k * 1.0e-6;
            T_mtq = cross3(m_sat, A_true * H_T_k);

            [k1q, k1w, k1h] = rhs_full_inertia(q_true, w_true, h_rw, T_rw_act, T_mtq, H_T_k, sun_o_k, sunlit, J_true, invJ_true, c);
            [k2q, k2w, k2h] = rhs_full_inertia(q_true + half_dt*k1q, w_true + half_dt*k1w, clamp3(h_rw + half_dt*k1h, c.rw_h_max), T_rw_act, T_mtq, H_T_k, sun_o_k, sunlit, J_true, invJ_true, c);
            [k3q, k3w, k3h] = rhs_full_inertia(q_true + half_dt*k2q, w_true + half_dt*k2w, clamp3(h_rw + half_dt*k2h, c.rw_h_max), T_rw_act, T_mtq, H_T_k, sun_o_k, sunlit, J_true, invJ_true, c);
            [k4q, k4w, k4h] = rhs_full_inertia(q_true + dt*k3q,      w_true + dt*k3w,      clamp3(h_rw + dt*k3h, c.rw_h_max),      T_rw_act, T_mtq, H_T_k, sun_o_k, sunlit, J_true, invJ_true, c);

            q_true = q_true + sixth_dt * (k1q + 2.0*k2q + 2.0*k3q + k4q);
            q_true = q_true / norm(q_true);
            w_true = w_true + sixth_dt * (k1w + 2.0*k2w + 2.0*k3w + k4w);
            h_rw   = clamp3(h_rw + sixth_dt * (k1h + 2.0*k2h + 2.0*k3h + k4h), c.rw_h_max);

            bg_true = bg_true + rrw_step * randn(3, 1);
        end
    end

    %% 4. Compute Run Metrics & Pass/Fail Verdict
    if last_above_1d < 0.0
        nadir_settle_s = 0.0;
    elseif last_above_1d < ((N_steps - 1) * dt - 1e-6)
        nadir_settle_s = (last_above_1d + dt) - t_switch;
    else
        nadir_settle_s = NaN;
    end

    if ss_count > 0
        nadir_ss_err_deg = sqrt(ss_nadir_sq / ss_count);
        est_ss_err_deg   = sqrt(ss_est_sq / ss_count);
    else
        nadir_ss_err_deg = NaN;
        est_ss_err_deg   = NaN;
    end

    bm_final_err_uT = norm(bm_hat - b_mag_true);
    max_h_rw_mNms   = max_h_abs * 1.0e3;

    run_passed = isfinite(detumble_rate)    && (detumble_rate < 0.5) && ...
                 isfinite(nadir_settle_s)   && (nadir_settle_s < 120.0) && ...
                 isfinite(nadir_ss_err_deg) && (nadir_ss_err_deg < 0.2) && ...
                 isfinite(est_ss_err_deg)   && (est_ss_err_deg < 0.5) && ...
                 (max_h_rw_mNms < 15.0) && ...
                 isfinite(fdi_delay)        && (fdi_delay < 10.0);

    res.w_fan               = w_fan;
    res.nadir_fan           = nadir_fan;
    res.est_fan             = est_fan;
    res.detumble_rate_deg_s = detumble_rate;
    res.nadir_settle_s      = nadir_settle_s;
    res.nadir_ss_err_deg    = nadir_ss_err_deg;
    res.est_ss_err_deg      = est_ss_err_deg;
    res.bm_final_err_uT     = bm_final_err_uT;
    res.max_h_rw_mNms       = max_h_rw_mNms;
    res.fdi_detect_delay_s  = fdi_delay;
    res.run_passed          = run_passed;
end

%% ========================================================================
%  PLANT DYNAMICS & STATISTICS HELPERS
% =========================================================================

function [q_dot, w_dot, h_dot] = rhs_full_inertia( ...
        q, w, h, T_rw, T_mtq, H_T, sun_o, sunlit, J_mat, invJ_mat, c)
% Coupled 3D LVLH rigid-body + RW dynamics with full 3x3 inertia & 4 live disturbances.
    inv_qn = 1.0 / sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);
    q1 = q(1)*inv_qn; q2 = q(2)*inv_qn; q3 = q(3)*inv_qn; q4 = q(4)*inv_qn;

    a11 = q1*q1 + q2*q2 - q3*q3 - q4*q4;
    a12 = 2.0 * (q2*q3 + q1*q4);
    a13 = 2.0 * (q2*q4 - q1*q3);

    a21 = 2.0 * (q2*q3 - q1*q4);
    a22 = q1*q1 - q2*q2 + q3*q3 - q4*q4;
    a23 = 2.0 * (q3*q4 + q1*q2);

    a31 = 2.0 * (q2*q4 + q1*q3);
    a32 = 2.0 * (q3*q4 - q1*q2);
    a33 = q1*q1 - q2*q2 - q3*q3 + q4*q4;

    w_bo = [w(1) + c.w_orbit * a12; ...
            w(2) + c.w_orbit * a22; ...
            w(3) + c.w_orbit * a32];

    n_b    = [a13; a23; a33];
    T_gg   = c.gg_coeff * cross3(n_b, J_mat * n_b);

    v_b    = [a11; a21; a31];
    T_aero = cross3(c.r_cp, -c.aero_force * v_b);

    if sunlit
        s_b   = [a11*sun_o(1) + a12*sun_o(2) + a13*sun_o(3); ...
                 a21*sun_o(1) + a22*sun_o(2) + a23*sun_o(3); ...
                 a31*sun_o(1) + a32*sun_o(2) + a33*sun_o(3)];
        T_srp = cross3(c.r_cp, -c.srp_force * s_b);
    else
        T_srp = [0.0; 0.0; 0.0];
    end

    B_b    = [a11*H_T(1) + a12*H_T(2) + a13*H_T(3); ...
              a21*H_T(1) + a22*H_T(2) + a23*H_T(3); ...
              a31*H_T(1) + a32*H_T(2) + a33*H_T(3)];
    T_res  = cross3(c.m_residual, B_b);
    T_dist = T_gg + T_aero + T_srp + T_res;

    H_tot = J_mat * w + h;
    gyro  = cross3(w, H_tot);
    w_dot = invJ_mat * (T_mtq + T_dist - T_rw - gyro);

    q_dot = 0.5 * [ -(q2*w_bo(1) + q3*w_bo(2) + q4*w_bo(3)); ...
                     q1*w_bo(1) + q3*w_bo(3) - q4*w_bo(2); ...
                     q1*w_bo(2) + q4*w_bo(1) - q2*w_bo(3); ...
                     q1*w_bo(3) + q2*w_bo(2) - q3*w_bo(1)];
    h_dot = T_rw;
end

function s = summarize_metric(x)
% Toolbox-independent summary statistics (mean, std, p95, p99, max, 3-sigma).
    xf = sort(x(isfinite(x)));
    if isempty(xf)
        s = struct('mean', NaN, 'std', NaN, 'p95', NaN, 'p99', NaN, ...
                   'max', NaN, 'three_sigma', NaN);
        return;
    end
    mu = mean(xf);
    sd = std(xf);
    s = struct( ...
        'mean',        mu, ...
        'std',         sd, ...
        'p95',         calc_pct(xf, 95.0), ...
        'p99',         calc_pct(xf, 99.0), ...
        'max',         xf(end), ...
        'three_sigma', mu + 3.0 * sd);
end

function val = calc_pct(xf_sorted, pct)
    n = numel(xf_sorted);
    if n == 1
        val = xf_sorted(1);
        return;
    end
    pos  = 1.0 + (pct / 100.0) * (n - 1.0);
    lo   = max(1, floor(pos));
    hi   = min(n, ceil(pos));
    val  = xf_sorted(lo) + (pos - lo) * (xf_sorted(hi) - xf_sorted(lo));
end

function c = cross3(a, b)
    c = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end

function y = clamp3(x, lim)
    y = max(-lim, min(lim, x));
end

function A = quat_to_dcm(q)
    inv_qn = 1.0 / sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);
    q1 = q(1)*inv_qn; q2 = q(2)*inv_qn; q3 = q(3)*inv_qn; q4 = q(4)*inv_qn;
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

function err_deg = quat_err_deg(q_est, q_true)
    qs = q_est(1)*q_true(1) + q_est(2)*q_true(2) + ...
         q_est(3)*q_true(3) + q_est(4)*q_true(4);
    qv = [ q_est(1)*q_true(2) - q_est(2)*q_true(1) - q_est(3)*q_true(4) + q_est(4)*q_true(3); ...
           q_est(1)*q_true(3) + q_est(2)*q_true(4) - q_est(3)*q_true(1) - q_est(4)*q_true(2); ...
           q_est(1)*q_true(4) - q_est(2)*q_true(3) + q_est(3)*q_true(2) - q_est(4)*q_true(1)];
    err_deg = (180.0 / pi) * 2.0 * atan2(norm(qv), abs(qs));
end
