function ukf_bench = adv_ukf_vs_mekf(acfg, p1, p2, p4, p5, env, st_sim)
% ADV_UKF_VS_MEKF Head-to-head benchmark of Crassidis & Markley USQUE
% (9-state Unscented Quaternion Estimator using Generalized Rodrigues
% Parameters) against a 9-state Multiplicative Extended Kalman Filter
% (MEKF) across nominal and large nonlinear initial attitude error regimes.
%
% State Vector (9-state, identical tuning & sensor suite for both filters):
%   - Attitude error : 3-DoF multiplicative error dtheta (MEKF) / GRP dp (USQUE)
%   - Gyro bias      : bg [rad/s] (3x1)
%   - Mag bias       : bm [uT]    (3x1)
%
% Conventions (100% consistent with Problem 1-5 and Phase 2 ADCS):
%   - Scalar-first passive Orbit->Body unit quaternion q = [qs; qv]
%   - DCM: A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
%   - Composition: A(q1 (x) q2) = A(q2) * A(q1)
%   - Multiplicative error: q_true = q_hat (x) [1; 0.5*dtheta]
%   - Vector measurement Jacobian wrt dtheta: +skew(A(q_hat) * r_O)
%   - Star Tracker residual: z_st = 2 * vec(conj(q_hat) (x) q_st_meas), H_st = [I3, 0, 0]
%
% Scenarios:
%   Scenario A (Nominal Mission, 0..5400 s, 54001 steps):
%     Initial error [15; -10; 20] deg (~26.9 deg), P0_att = (25 deg)^2.
%     Fuses 10 Hz Problem 5 magnetometer + 1 Hz Sun sensor (outside eclipse) +
%     2 Hz Zenith Star Tracker (outside Sun/Earth/Rate blinding).
%     Demonstrates arcsecond steady-state accuracy with Star Tracker lock,
%     seamless eclipse/blinding handoff, NEES consistency (~3.0), and
%     online magnetometer bias [3; 5; 6] uT convergence.
%
%   Scenario B (Large Nonlinear Error Stress, 0..1800 s, 18001 steps):
%     Initial error [60; -45; 55] deg (~95-103 deg), P0_att = (60 deg)^2.
%     Coarse lost-in-space acquisition (10 Hz magnetometer + 1 Hz Sun sensor,
%     Star Tracker unacquired) where first-order linearized MEKF experiences
%     nonlinear linearization lag/overshoot while sigma-point USQUE captures
%     2nd/3rd-order SO(3) attitude curvature cleanly.
%
% Output struct ukf_bench fields:
%   nom    - struct: t, err_mekf_deg, err_ukf_deg, bm_mekf, bm_ukf,
%            nees_mekf, nees_ukf, rms_mekf_st_deg, rms_ukf_st_deg,
%            rms_mekf_ss_deg, rms_ukf_ss_deg, bm_err_mekf_uT,
%            bm_err_ukf_uT, ms_per_step_mekf, ms_per_step_ukf,
%            mean_nees_mekf, mean_nees_ukf
%   stress - struct: t, err_mekf_deg, err_ukf_deg, conv_time_mekf_s,
%            conv_time_ukf_s, rms_mekf_deg, rms_ukf_deg,
%            final_err_mekf_deg, final_err_ukf_deg

    %% 1. Extract Shared Trajectory & Sensor Data
    t_full     = p1.t;
    num_full   = numel(t_full);
    dt         = acfg.base.dt;
    wo         = acfg.base.w_orbit;
    sun_stride = acfg.mekf_sun_stride;

    data_full.t        = t_full;
    data_full.q_true   = p2.q;
    data_full.H_uT     = p4.H * acfg.base.T_to_uT;
    data_full.Bm_p     = p5.Bm_p;
    data_full.w_gyro   = env.w_gyro_meas;
    data_full.sun_orb  = env.sun_orb;
    data_full.sun_meas = env.sun_body_meas;
    data_full.in_sun   = logical(env.in_sunlight);
    data_full.q_st     = st_sim.q_st_meas;
    data_full.st_valid = logical(st_sim.valid);

    %% 2. Build Physically Matched Discrete Process & Measurement Noise
    % Note: adcs_space_environment simulates discrete sample noise
    % gyro_sigma_arw * randn per dt step and random walk gyro_sigma_rrw * sqrt(dt).
    % Matching Q_d to the physical discrete sensor noise ensures statistically
    % consistent 3-DoF attitude NEES (~3.0) and optimal arcsec ST fusion.
    I3 = eye(3);
    sigma_g_step = 1.05 * acfg.gyro_sigma_arw * dt;
    q_bg_cont    = acfg.gyro_sigma_rrw^2;
    q_bm_cont    = acfg.mekf_q_bm;

    Q_d = zeros(9, 9);
    Q_d(1:3, 1:3) = (sigma_g_step^2 + (1.0 / 3.0) * q_bg_cont * (dt^3)) * I3;
    Q_d(1:3, 4:6) = (-0.5 * q_bg_cont * (dt^2)) * I3;
    Q_d(4:6, 1:3) = Q_d(1:3, 4:6);
    Q_d(4:6, 4:6) = (q_bg_cont * dt) * I3;
    Q_d(7:9, 7:9) = (q_bm_cont * dt) * I3;

    fcfg.dt         = dt;
    fcfg.wo         = wo;
    fcfg.sun_stride = sun_stride;
    fcfg.Q_d        = Q_d;
    fcfg.R_m        = (acfg.base.sigma_m^2) * I3;
    fcfg.R_s        = (acfg.sun_sigma_rad^2) * I3;
    fcfg.R_st       = diag([acfg.st_sigma_xy_rad^2, ...
                            acfg.st_sigma_xy_rad^2, ...
                            acfg.st_sigma_z_rad^2]);
    fcfg.P0_bg      = acfg.mekf_P0_bg;
    fcfg.P0_bm      = acfg.mekf_P0_bm;

    % Crassidis-Markley USQUE scaled unscented & GRP parameters
    fcfg.alpha = acfg.ukf_alpha;
    fcfg.beta  = acfg.ukf_beta;
    fcfg.kappa = acfg.ukf_kappa;
    fcfg.a_mrp = acfg.ukf_a_mrp;
    fcfg.f_mrp = acfg.ukf_f_mrp;

    %% 3. Scenario A — Nominal Mission (Full 5400 s, Mag + Sun + Star Tracker)
    sc_nom.init_err_deg = acfg.ukf_nom_init_err_deg(:);
    sc_nom.P0_att_deg   = acfg.mekf_P0_att_deg;
    sc_nom.use_st       = true;

    res_nom_mekf = run_mekf_9state(data_full, fcfg, sc_nom);
    res_nom_ukf  = run_usque_9state(data_full, fcfg, sc_nom);

    % Steady-state accuracy metrics (t >= 600 s)
    ss_mask    = (t_full >= 600.0);
    st_unblind = ~(logical(st_sim.blind_sun) | logical(st_sim.blind_earth) | ...
                   logical(st_sim.blind_rate));
    st_ss_mask = ss_mask & st_unblind;
    if ~any(st_ss_mask)
        st_ss_mask = ss_mask & data_full.st_valid;
    end

    if any(st_ss_mask)
        rms_mekf_st_deg = sqrt(mean(res_nom_mekf.err_deg(st_ss_mask).^2));
        rms_ukf_st_deg  = sqrt(mean(res_nom_ukf.err_deg(st_ss_mask).^2));
    else
        rms_mekf_st_deg = NaN;
        rms_ukf_st_deg  = NaN;
    end

    rms_mekf_ss_deg = sqrt(mean(res_nom_mekf.err_deg(ss_mask).^2));
    rms_ukf_ss_deg  = sqrt(mean(res_nom_ukf.err_deg(ss_mask).^2));

    b_true = acfg.base.b(:);
    bm_err_mekf_uT = res_nom_mekf.bm_hat(:, end) - b_true;
    bm_err_ukf_uT  = res_nom_ukf.bm_hat(:, end)  - b_true;

    nom.t                = t_full;
    nom.err_mekf_deg     = res_nom_mekf.err_deg;
    nom.err_ukf_deg      = res_nom_ukf.err_deg;
    nom.bm_mekf          = res_nom_mekf.bm_hat;
    nom.bm_ukf           = res_nom_ukf.bm_hat;
    nom.nees_mekf        = res_nom_mekf.nees;
    nom.nees_ukf         = res_nom_ukf.nees;
    nom.rms_mekf_st_deg  = rms_mekf_st_deg;
    nom.rms_ukf_st_deg   = rms_ukf_st_deg;
    nom.rms_mekf_ss_deg  = rms_mekf_ss_deg;
    nom.rms_ukf_ss_deg   = rms_ukf_ss_deg;
    nom.bm_err_mekf_uT   = bm_err_mekf_uT;
    nom.bm_err_ukf_uT    = bm_err_ukf_uT;
    nom.ms_per_step_mekf = res_nom_mekf.ms_per_step;
    nom.ms_per_step_ukf  = res_nom_ukf.ms_per_step;
    nom.mean_nees_mekf   = mean(res_nom_mekf.nees(ss_mask));
    nom.mean_nees_ukf    = mean(res_nom_ukf.nees(ss_mask));

    %% 4. Scenario B — Large Nonlinear Error Stress (95+ deg, 0..1800 s)
    % Coarse lost-in-space recovery using nonlinear vector sensors (10 Hz
    % magnetometer + 1 Hz Sun sensor, Star Tracker unacquired) with large
    % initial covariance P0_att = (60 deg)^2.
    idx_str_end = find(t_full <= acfg.ukf_stress_t_end + 1e-9, 1, 'last');
    if isempty(idx_str_end)
        idx_str_end = min(18001, num_full);
    end

    data_str.t        = t_full(1:idx_str_end);
    data_str.q_true   = p2.q(:, 1:idx_str_end);
    data_str.H_uT     = data_full.H_uT(:, 1:idx_str_end);
    data_str.Bm_p     = data_full.Bm_p(:, 1:idx_str_end);
    data_str.w_gyro   = data_full.w_gyro(:, 1:idx_str_end);
    data_str.sun_orb  = data_full.sun_orb(:, 1:idx_str_end);
    data_str.sun_meas = data_full.sun_meas(:, 1:idx_str_end);
    data_str.in_sun   = data_full.in_sun(1:idx_str_end);
    data_str.q_st     = data_full.q_st(:, 1:idx_str_end);
    data_str.st_valid = false(1, idx_str_end);

    sc_str.init_err_deg = acfg.ukf_stress_init_err_deg(:);
    sc_str.P0_att_deg   = acfg.ukf_stress_P0_att_deg;
    sc_str.use_st       = false;

    res_str_mekf = run_mekf_9state(data_str, fcfg, sc_str);
    res_str_ukf  = run_usque_9state(data_str, fcfg, sc_str);

    stress.t                  = data_str.t;
    stress.err_mekf_deg       = res_str_mekf.err_deg;
    stress.err_ukf_deg        = res_str_ukf.err_deg;
    stress.conv_time_mekf_s   = calc_conv_time(data_str.t, res_str_mekf.err_deg, 2.0);
    stress.conv_time_ukf_s    = calc_conv_time(data_str.t, res_str_ukf.err_deg, 2.0);
    stress.rms_mekf_deg       = sqrt(mean(res_str_mekf.err_deg.^2));
    stress.rms_ukf_deg        = sqrt(mean(res_str_ukf.err_deg.^2));
    stress.final_err_mekf_deg = res_str_mekf.err_deg(end);
    stress.final_err_ukf_deg  = res_str_ukf.err_deg(end);

    %% 5. Pack Output Struct
    ukf_bench.nom    = nom;
    ukf_bench.stress = stress;
end

%% ========================================================================
%  FILTER 1: 9-STATE MULTIPLICATIVE EXTENDED KALMAN FILTER (MEKF)
% =========================================================================

function res = run_mekf_9state(data, fcfg, sc)
% RUN_MEKF_9STATE Runs 9-state Joseph-form MEKF fusing Sun (1 Hz),
% Magnetometer (10 Hz), and optional Star Tracker (2 Hz).

    t        = data.t;
    num_pts  = numel(t);
    dt       = fcfg.dt;
    wo       = fcfg.wo;
    s_stride = fcfg.sun_stride;
    use_st   = sc.use_st;

    q_true   = data.q_true;
    H_uT     = data.H_uT;
    Bm_p     = data.Bm_p;
    w_gyro   = data.w_gyro;
    sun_orb  = data.sun_orb;
    sun_meas = data.sun_meas;
    in_sun   = data.in_sun;
    q_st     = data.q_st;
    st_valid = data.st_valid;

    I3   = eye(3);
    I9   = eye(9);
    Q_d  = fcfg.Q_d;
    R_m  = fcfg.R_m;
    R_s  = fcfg.R_s;
    R_st = fcfg.R_st;

    A_c = zeros(9, 9);
    A_c(1:3, 4:6) = -I3;

    H_s  = zeros(3, 9);
    H_m  = zeros(3, 9);
    H_m(:, 7:9) = I3;
    H_st = zeros(3, 9);
    H_st(:, 1:3) = I3;

    % Preallocate outputs
    bm_hat  = zeros(3, num_pts);
    err_deg = zeros(1, num_pts);
    nees    = zeros(1, num_pts);

    % Initialize state & covariance
    q_err0 = euler321_to_quat(deg2rad(sc.init_err_deg));
    q_cur  = quat_mul_single(q_true(:, 1), q_err0);
    q_cur  = q_cur / norm(q_cur);
    if dot(q_cur, q_true(:, 1)) < 0.0
        q_cur = -q_cur;
    end
    bg_cur = zeros(3, 1);
    bm_cur = zeros(3, 1);

    P = diag([ ...
        repmat(deg2rad(sc.P0_att_deg)^2, 1, 3), ...
        repmat(fcfg.P0_bg^2, 1, 3), ...
        repmat(fcfg.P0_bm^2, 1, 3)]);

    bm_hat(:, 1) = bm_cur;
    [err_deg(1), nees(1)] = eval_att_metrics(q_cur, q_true(:, 1), P(1:3, 1:3));

    A_hat = quat_to_dcm(q_cur);

    t_start = tic;
    for k = 2:num_pts
        % 1. Time Update (k-1 -> k)
        phi_hat  = atan2(A_hat(2, 3), A_hat(3, 3));
        w_bi_hat = w_gyro(:, k-1) - bg_cur;
        w_bo_hat = w_bi_hat + [0.0; wo * cos(phi_hat); -wo * sin(phi_hat)];

        q_cur = quat_mul_single(q_cur, rotvec_to_quat_single(w_bo_hat * dt));
        q_cur = q_cur / norm(q_cur);

        A_c(1:3, 1:3) = -skew3(w_bo_hat);
        Adt = A_c * dt;
        F   = I9 + Adt + 0.5 * (Adt * Adt);
        P   = F * P * F' + Q_d;
        P   = 0.5 * (P + P');

        % 2. Digital Sun Sensor Update (1 Hz outside eclipse)
        if in_sun(k) && (k == 2 || mod(k - 1, s_stride) == 0)
            A_hat  = quat_to_dcm(q_cur);
            s_pred = A_hat * sun_orb(:, k);
            nu_s   = sun_meas(:, k) - s_pred;

            H_s(:, 1:3) = skew3(s_pred);
            S_s  = H_s * P * H_s' + R_s;
            K_s  = (P * H_s') / S_s;
            dx_s = K_s * nu_s;

            q_cur  = quat_mul_single(q_cur, rotvec_to_quat_single(dx_s(1:3)));
            q_cur  = q_cur / norm(q_cur);
            bg_cur = bg_cur + dx_s(4:6);
            bm_cur = bm_cur + dx_s(7:9);

            IKH_s = I9 - K_s * H_s;
            P     = IKH_s * P * IKH_s' + K_s * R_s * K_s';
            P     = 0.5 * (P + P');
        end

        % 3. Magnetometer Update (10 Hz)
        A_hat       = quat_to_dcm(q_cur);
        B_pred_body = A_hat * H_uT(:, k);
        nu_m        = Bm_p(:, k) - (B_pred_body + bm_cur);

        H_m(:, 1:3) = skew3(B_pred_body);
        S_m  = H_m * P * H_m' + R_m;
        K_m  = (P * H_m') / S_m;
        dx_m = K_m * nu_m;

        q_cur  = quat_mul_single(q_cur, rotvec_to_quat_single(dx_m(1:3)));
        q_cur  = q_cur / norm(q_cur);
        bg_cur = bg_cur + dx_m(4:6);
        bm_cur = bm_cur + dx_m(7:9);

        IKH_m = I9 - K_m * H_m;
        P     = IKH_m * P * IKH_m' + K_m * R_m * K_m';
        P     = 0.5 * (P + P');

        % 4. Zenith Star Tracker Update (2 Hz when unblinded)
        if use_st && st_valid(k)
            q_err_st = quat_mul_single(quat_conj_single(q_cur), q_st(:, k));
            if q_err_st(1) < 0.0
                q_err_st = -q_err_st;
            end
            nu_st = 2.0 * q_err_st(2:4);

            S_st  = P(1:3, 1:3) + R_st;
            K_st  = P(:, 1:3) / S_st;
            dx_st = K_st * nu_st;

            q_cur  = quat_mul_single(q_cur, rotvec_to_quat_single(dx_st(1:3)));
            q_cur  = q_cur / norm(q_cur);
            bg_cur = bg_cur + dx_st(4:6);
            bm_cur = bm_cur + dx_st(7:9);

            IKH_st = I9 - K_st * H_st;
            P      = IKH_st * P * IKH_st' + K_st * R_st * K_st';
            P      = 0.5 * (P + P');
        end

        A_hat        = quat_to_dcm(q_cur);
        bm_hat(:, k) = bm_cur;
        [err_deg(k), nees(k)] = eval_att_metrics(q_cur, q_true(:, k), P(1:3, 1:3));
    end
    elapsed_s = toc(t_start);

    res.bm_hat      = bm_hat;
    res.err_deg     = err_deg;
    res.nees        = nees;
    res.ms_per_step = (elapsed_s / (num_pts - 1)) * 1e3;
end

%% ========================================================================
%  FILTER 2: CRASSIDIS & MARKLEY 9-STATE USQUE (UNSCENTED QUATERNION FILTER)
% =========================================================================

function res = run_usque_9state(data, fcfg, sc)
% RUN_USQUE_9STATE Vectorized 9-state Crassidis & Markley USQUE using
% 2n+1 = 19 sigma points and Generalized Rodrigues Parameters (dp, bg, bm).

    t        = data.t;
    num_pts  = numel(t);
    dt       = fcfg.dt;
    wo       = fcfg.wo;
    s_stride = fcfg.sun_stride;
    use_st   = sc.use_st;

    q_true   = data.q_true;
    H_uT     = data.H_uT;
    Bm_p     = data.Bm_p;
    w_gyro   = data.w_gyro;
    sun_orb  = data.sun_orb;
    sun_meas = data.sun_meas;
    in_sun   = data.in_sun;
    q_st     = data.q_st;
    st_valid = data.st_valid;

    Q_d  = fcfg.Q_d;
    R_m  = fcfg.R_m;
    R_s  = fcfg.R_s;
    R_st = fcfg.R_st;

    % Scaled Unscented Transform parameters (n = 9, 19 sigma points)
    n      = 9;
    n_sig  = 2 * n + 1;
    alpha  = fcfg.alpha;
    beta   = fcfg.beta;
    kappa  = fcfg.kappa;
    lambda = (alpha^2) * (n + kappa) - n;
    c_val  = n + lambda;
    sqrt_c = sqrt(c_val);

    Wm = repmat(0.5 / c_val, n_sig, 1);
    Wm(1) = lambda / c_val;
    Wc = Wm;
    Wc(1) = lambda / c_val + (1.0 - alpha^2 + beta);
    Wc_row = Wc';

    a_mrp = fcfg.a_mrp;
    f_mrp = fcfg.f_mrp;

    % Preallocate outputs
    bm_hat  = zeros(3, num_pts);
    err_deg = zeros(1, num_pts);
    nees    = zeros(1, num_pts);

    % Initialize state & covariance (identical to MEKF)
    q_err0 = euler321_to_quat(deg2rad(sc.init_err_deg));
    q_cur  = quat_mul_single(q_true(:, 1), q_err0);
    q_cur  = q_cur / norm(q_cur);
    if dot(q_cur, q_true(:, 1)) < 0.0
        q_cur = -q_cur;
    end
    bg_cur = zeros(3, 1);
    bm_cur = zeros(3, 1);

    P = diag([ ...
        repmat(deg2rad(sc.P0_att_deg)^2, 1, 3), ...
        repmat(fcfg.P0_bg^2, 1, 3), ...
        repmat(fcfg.P0_bm^2, 1, 3)]);

    bm_hat(:, 1) = bm_cur;
    [err_deg(1), nees(1)] = eval_att_metrics(q_cur, q_true(:, 1), P(1:3, 1:3));

    zeros91 = zeros(9, 1);

    t_start = tic;
    for k = 2:num_pts
        %% 1. USQUE Time Propagation (k-1 -> k) across 19 Sigma Points
        L = safe_chol_9(P);
        x_bar = [0.0; 0.0; 0.0; bg_cur; bm_cur];
        sL    = sqrt_c * L;
        X_sig = x_bar + [zeros91, sL, -sL];                     % 9 x 19

        % Map GRP perturbations dp_i -> dq_i and form q_sig_i = q_cur (x) dq_i
        dq_sig = grp_to_quat_vec(X_sig(1:3, :), a_mrp, f_mrp);  % 4 x 19
        q_sig  = quat_mul_1_by_N(q_cur, dq_sig);                % 4 x 19

        % Extract roll angle phi_i = atan2(A_i(2,3), A_i(3,3)) for all 19 pts
        q1 = q_sig(1, :); q2 = q_sig(2, :);
        q3 = q_sig(3, :); q4 = q_sig(4, :);
        phi_sig = atan2(2.0 * (q3 .* q4 + q1 .* q2), ...
                        q1 .* q1 - q2 .* q2 - q3 .* q3 + q4 .* q4);

        % Propagate all 19 sigma quaternions via exact exponential step
        w_bi_sig = w_gyro(:, k-1) - X_sig(4:6, :);              % 3 x 19
        w_bo_sig = [w_bi_sig(1, :); ...
                    w_bi_sig(2, :) + wo * cos(phi_sig); ...
                    w_bi_sig(3, :) - wo * sin(phi_sig)];
        dq_step  = rotvec_to_quat_vec(w_bo_sig * dt);           % 4 x 19
        q_prop   = quat_mul_N_by_N(q_sig, dq_step);             % 4 x 19
        q_prop   = q_prop ./ sqrt(sum(q_prop .* q_prop, 1));

        % Compute propagated error GRPs relative to center propagated q_prop(:,1)
        q_prop0   = q_prop(:, 1);
        dq_prop   = quat_mul_1_by_N(quat_conj_single(q_prop0), q_prop);
        neg_mask  = (dq_prop(1, :) < 0.0);
        if any(neg_mask)
            dq_prop(:, neg_mask) = -dq_prop(:, neg_mask);
        end
        dp_prop = quat_to_grp_vec(dq_prop, a_mrp, f_mrp);       % 3 x 19
        dp_prop(:, 1) = 0.0;

        X_prop = [dp_prop; X_sig(4:9, :)];                      % 9 x 19
        x_pred = X_prop * Wm;                                   % 9 x 1
        dX_p   = X_prop - x_pred;                               % 9 x 19
        P      = (dX_p .* Wc_row) * dX_p' + Q_d;
        P      = ensure_spd_9(0.5 * (P + P'));

        % Re-center mean quaternion at predicted GRP mean
        dq_mean = grp_to_quat_single(x_pred(1:3), a_mrp, f_mrp);
        q_cur   = quat_mul_single(q_prop0, dq_mean);
        q_cur   = q_cur / norm(q_cur);
        bg_cur  = x_pred(4:6);
        bm_cur  = x_pred(7:9);

        %% 2. Digital Sun Sensor Nonlinear USQUE Update (1 Hz outside eclipse)
        if in_sun(k) && (k == 2 || mod(k - 1, s_stride) == 0)
            [q_cur, bg_cur, bm_cur, P] = usque_update_vector( ...
                q_cur, bg_cur, bm_cur, P, sun_orb(:, k), sun_meas(:, k), ...
                R_s, false, sqrt_c, Wm, Wc_row, a_mrp, f_mrp);
        end

        %% 3. Magnetometer Nonlinear USQUE Update (10 Hz)
        [q_cur, bg_cur, bm_cur, P] = usque_update_vector( ...
            q_cur, bg_cur, bm_cur, P, H_uT(:, k), Bm_p(:, k), ...
            R_m, true, sqrt_c, Wm, Wc_row, a_mrp, f_mrp);

        %% 4. Zenith Star Tracker Nonlinear USQUE Update (2 Hz when unblinded)
        if use_st && st_valid(k)
            [q_cur, bg_cur, bm_cur, P] = usque_update_star_tracker( ...
                q_cur, bg_cur, bm_cur, P, q_st(:, k), ...
                R_st, sqrt_c, Wm, Wc_row, a_mrp, f_mrp);
        end

        bm_hat(:, k) = bm_cur;
        [err_deg(k), nees(k)] = eval_att_metrics(q_cur, q_true(:, k), P(1:3, 1:3));
    end
    elapsed_s = toc(t_start);

    res.bm_hat      = bm_hat;
    res.err_deg     = err_deg;
    res.nees        = nees;
    res.ms_per_step = (elapsed_s / (num_pts - 1)) * 1e3;
end

%% ========================================================================
%  USQUE MEASUREMENT UPDATE HELPERS
% =========================================================================

function [q_cur, bg_cur, bm_cur, P] = usque_update_vector( ...
        q_cur, bg_cur, bm_cur, P, r_orb, z_meas, R_meas, add_bm, ...
        sqrt_c, Wm, Wc_row, a_mrp, f_mrp)
% USQUE_UPDATE_VECTOR Exact nonlinear unscented measurement update for a
% 3D vector sensor (Magnetometer with bias bm or Sun Sensor without bias).

    L     = safe_chol_9(P);
    sL    = sqrt_c * L;
    dX    = [zeros(9, 1), sL, -sL];                             % 9 x 19
    x_bar = [0.0; 0.0; 0.0; bg_cur; bm_cur];
    X_sig = x_bar + dX;                                         % 9 x 19

    dq_sig = grp_to_quat_vec(X_sig(1:3, :), a_mrp, f_mrp);      % 4 x 19
    q_sig  = quat_mul_1_by_N(q_cur, dq_sig);                    % 4 x 19

    % Nonlinear vector rotation y_i = A(q_i) * r_orb (+ bm_i for magnetometer)
    Y_sig = rotate_vec_by_quats(q_sig, r_orb);                  % 3 x 19
    if add_bm
        Y_sig = Y_sig + X_sig(7:9, :);
    end

    y_bar = Y_sig * Wm;                                         % 3 x 1
    dY    = Y_sig - y_bar;                                      % 3 x 19

    P_yy = (dY .* Wc_row) * dY' + R_meas;
    P_yy = 0.5 * (P_yy + P_yy');
    P_xy = (dX .* Wc_row) * dY';                                % 9 x 3

    [K, P_next] = safe_ukf_gain_and_cov(P, P_xy, P_yy, dY, R_meas, Wc_row);

    dx = K * (z_meas - y_bar);
    dq_upd = grp_to_quat_single(dx(1:3), a_mrp, f_mrp);
    q_cur  = quat_mul_single(q_cur, dq_upd);
    q_cur  = q_cur / norm(q_cur);
    bg_cur = bg_cur + dx(4:6);
    bm_cur = bm_cur + dx(7:9);
    P      = P_next;
end

function [q_cur, bg_cur, bm_cur, P] = usque_update_star_tracker( ...
        q_cur, bg_cur, bm_cur, P, q_st_meas, R_st, ...
        sqrt_c, Wm, Wc_row, a_mrp, f_mrp)
% USQUE_UPDATE_STAR_TRACKER Unscented Star Tracker quaternion measurement
% update using residual z_st = 2*vec(conj(q_mean) (x) q_st_meas) and
% predicted sigma residuals y_i = 2*vec(conj(q_mean) (x) q_sigma_i).

    L     = safe_chol_9(P);
    sL    = sqrt_c * L;
    dX    = [zeros(9, 1), sL, -sL];                             % 9 x 19
    dq_sig = grp_to_quat_vec(dX(1:3, :), a_mrp, f_mrp);         % 4 x 19

    % Since q_sigma_i = q_cur (x) dq_i, conj(q_cur) (x) q_sigma_i = dq_i
    neg_mask = (dq_sig(1, :) < 0.0);
    if any(neg_mask)
        dq_sig(:, neg_mask) = -dq_sig(:, neg_mask);
    end
    Y_sig = 2.0 * dq_sig(2:4, :);                               % 3 x 19

    % Measured Star Tracker attitude residual relative to q_cur
    q_err_z = quat_mul_single(quat_conj_single(q_cur), q_st_meas);
    if q_err_z(1) < 0.0
        q_err_z = -q_err_z;
    end
    z_st = 2.0 * q_err_z(2:4);

    y_bar = Y_sig * Wm;                                         % 3 x 1
    dY    = Y_sig - y_bar;                                      % 3 x 19

    P_yy = (dY .* Wc_row) * dY' + R_st;
    P_yy = 0.5 * (P_yy + P_yy');
    P_xy = (dX .* Wc_row) * dY';                                % 9 x 3

    [K, P_next] = safe_ukf_gain_and_cov(P, P_xy, P_yy, dY, R_st, Wc_row);

    dx = K * (z_st - y_bar);
    dq_upd = grp_to_quat_single(dx(1:3), a_mrp, f_mrp);
    q_cur  = quat_mul_single(q_cur, dq_upd);
    q_cur  = q_cur / norm(q_cur);
    bg_cur = bg_cur + dx(4:6);
    bm_cur = bm_cur + dx(7:9);
    P      = P_next;
end

function [K, P_next] = safe_ukf_gain_and_cov(P, P_xy, P_yy, dY, R_meas, Wc_row)
% SAFE_UKF_GAIN_AND_COV Computes Kalman gain K and posterior covariance
% P_next = P - K*P_yy*K'. If negative scaled center weight Wc(1) causes
% loss of strict positive definiteness on an extreme nonlinear step, falls
% back cleanly to the positive-weight Schur complement P_yy_pos.

    [~, flag_yy] = chol(P_yy, 'lower');
    if flag_yy == 0
        K      = P_xy / P_yy;
        P_cand = P - K * P_yy * K';
        P_cand = 0.5 * (P_cand + P_cand');
        [~, flag_p] = chol(P_cand + 1e-15 * eye(9), 'lower');
        if flag_p == 0
            P_next = P_cand;
            return;
        end
    end

    % Positive-weight fallback (guaranteed Schur-complement SPD)
    P_yy_pos = (dY(:, 2:end) .* Wc_row(2:end)) * dY(:, 2:end)' + R_meas;
    P_yy_pos = 0.5 * (P_yy_pos + P_yy_pos');
    K        = P_xy / P_yy_pos;
    P_cand   = P - K * P_yy_pos * K';
    P_next   = ensure_spd_9(0.5 * (P_cand + P_cand'));
end

%% ========================================================================
%  MATHEMATICAL, QUATERNION, GRP & LINEAR ALGEBRA HELPERS
% =========================================================================

function L = safe_chol_9(P)
% SAFE_CHOL_9 Numerically rock-solid lower Cholesky factor of a 9x9 SPD
% covariance matrix with eigendecomposition PSD clamp fallback.
    Ps = 0.5 * (P + P');
    [L, flag] = chol(Ps + 1e-15 * eye(9), 'lower');
    if flag == 0
        return;
    end
    Ps = ensure_spd_9(Ps);
    [L, flag2] = chol(Ps, 'lower');
    if flag2 ~= 0
        [V, D] = eig(Ps);
        d      = max(real(diag(D)), 1e-12);
        P_fix  = V * diag(d) * V';
        L      = chol(0.5 * (P_fix + P_fix') + 1e-12 * eye(9), 'lower');
    end
end

function P_spd = ensure_spd_9(P)
% ENSURE_SPD_9 Guarantees strict symmetry and positive definiteness (9x9).
    Ps = 0.5 * (P + P');
    [~, flag] = chol(Ps + 1e-15 * eye(9), 'lower');
    if flag == 0
        P_spd = Ps;
        return;
    end
    [V, D] = eig(Ps);
    d      = max(real(diag(D)), 1e-14);
    P_rec  = V * diag(d) * V';
    P_spd  = 0.5 * (P_rec + P_rec');
end

function [err_deg, nees_val] = eval_att_metrics(q_est, q_true, P_att)
% EVAL_ATT_METRICS Computes exact 3D rotation angle error [deg] and 3-DoF
% attitude Normalized Estimation Error Squared (NEES = e' * inv(P_att) * e).
    q_err = quat_mul_single(quat_conj_single(q_est), q_true);
    if q_err(1) < 0.0
        q_err = -q_err;
    end
    qv_n = norm(q_err(2:4));
    ang  = 2.0 * atan2(qv_n, q_err(1));
    err_deg = rad2deg(ang);
    if qv_n > 1e-12
        e_att = (ang / qv_n) * q_err(2:4);
    else
        e_att = 2.0 * q_err(2:4);
    end
    P_reg    = 0.5 * (P_att + P_att') + 1e-15 * eye(3);
    nees_val = max(0.0, e_att' * (P_reg \ e_att));
end

function conv_s = calc_conv_time(t, err_deg, thresh_deg)
% CALC_CONV_TIME Returns the first time [s] at which err_deg drops below
% thresh_deg and remains strictly below thresh_deg until the end of the run.
    last_above = find(err_deg >= thresh_deg, 1, 'last');
    if isempty(last_above)
        conv_s = t(1);
    elseif last_above < numel(t)
        conv_s = t(last_above + 1);
    else
        conv_s = NaN;
    end
end

function S = skew3(v)
% SKEW3 3x3 skew-symmetric cross-product matrix [v]_x.
    S = [  0.0,  -v(3),  v(2); ...
          v(3),   0.0,  -v(1); ...
         -v(2),  v(1),   0.0];
end

function A = quat_to_dcm(q)
% QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion q.
    q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4);
    A = [q1*q1 + q2*q2 - q3*q3 - q4*q4, 2.0*(q2*q3 + q1*q4),           2.0*(q2*q4 - q1*q3); ...
         2.0*(q2*q3 - q1*q4),           q1*q1 - q2*q2 + q3*q3 - q4*q4, 2.0*(q3*q4 + q1*q2); ...
         2.0*(q2*q4 + q1*q3),           2.0*(q3*q4 - q1*q2),           q1*q1 - q2*q2 - q3*q3 + q4*q4];
end

function Y = rotate_vec_by_quats(Q, v)
% ROTATE_VEC_BY_QUATS Vectorized passive rotation Y(:,i) = A(Q(:,i)) * v
% for 4xN unit quaternions Q and 3x1 vector v using Rodrigues identity:
%   A(q)*v = v - qs*t + qv x t,  where t = 2*(qv x v).
    qs = Q(1, :);
    qx = Q(2, :); qy = Q(3, :); qz = Q(4, :);
    vx = v(1);    vy = v(2);    vz = v(3);

    tx = 2.0 * (qy * vz - qz * vy);
    ty = 2.0 * (qz * vx - qx * vz);
    tz = 2.0 * (qx * vy - qy * vx);

    Y = [vx - qs .* tx + (qy .* tz - qz .* ty); ...
         vy - qs .* ty + (qz .* tx - qx .* tz); ...
         vz - qs .* tz + (qx .* ty - qy .* tx)];
end

function qc = quat_conj_single(q)
% QUAT_CONJ_SINGLE Conjugate of scalar-first unit quaternion.
    qc = [q(1); -q(2); -q(3); -q(4)];
end

function q = quat_mul_single(qa, qb)
% QUAT_MUL_SINGLE Hamilton product qa (x) qb for scalar-first quaternions.
    q = [qa(1)*qb(1) - qa(2)*qb(2) - qa(3)*qb(3) - qa(4)*qb(4); ...
         qa(1)*qb(2) + qa(2)*qb(1) + qa(3)*qb(4) - qa(4)*qb(3); ...
         qa(1)*qb(3) - qa(2)*qb(4) + qa(3)*qb(1) + qa(4)*qb(2); ...
         qa(1)*qb(4) + qa(2)*qb(3) - qa(3)*qb(2) + qa(4)*qb(1)];
end

function Q = quat_mul_1_by_N(qa, Qb)
% QUAT_MUL_1_BY_N Vectorized Hamilton product qa (x) Qb(:, i) (4x1 by 4xN).
    a1 = qa(1); a2 = qa(2); a3 = qa(3); a4 = qa(4);
    b1 = Qb(1, :); b2 = Qb(2, :); b3 = Qb(3, :); b4 = Qb(4, :);
    Q = [a1*b1 - a2*b2 - a3*b3 - a4*b4; ...
         a1*b2 + a2*b1 + a3*b4 - a4*b3; ...
         a1*b3 - a2*b4 + a3*b1 + a4*b2; ...
         a1*b4 + a2*b3 - a3*b2 + a4*b1];
end

function Q = quat_mul_N_by_N(Qa, Qb)
% QUAT_MUL_N_BY_N Vectorized column-wise Hamilton product Qa(:,i) (x) Qb(:,i).
    a1 = Qa(1, :); a2 = Qa(2, :); a3 = Qa(3, :); a4 = Qa(4, :);
    b1 = Qb(1, :); b2 = Qb(2, :); b3 = Qb(3, :); b4 = Qb(4, :);
    Q = [a1.*b1 - a2.*b2 - a3.*b3 - a4.*b4; ...
         a1.*b2 + a2.*b1 + a3.*b4 - a4.*b3; ...
         a1.*b3 - a2.*b4 + a3.*b1 + a4.*b2; ...
         a1.*b4 + a2.*b3 - a3.*b2 + a4.*b1];
end

function dq = rotvec_to_quat_single(dtheta)
% ROTVEC_TO_QUAT_SINGLE Exact exponential map exp(0.5*dtheta) -> 4x1 quat.
    ang = norm(dtheta);
    if ang > 1e-8
        half_ang = 0.5 * ang;
        dq = [cos(half_ang); (sin(half_ang) / ang) * dtheta];
    else
        ang2 = ang * ang;
        dq = [1.0 - 0.125 * ang2; (0.5 - ang2 / 48.0) * dtheta];
    end
end

function dQ = rotvec_to_quat_vec(Dtheta)
% ROTVEC_TO_QUAT_VEC Vectorized exponential map for 3xN rotation vectors.
    ang2   = sum(Dtheta .* Dtheta, 1);
    ang    = sqrt(ang2);
    big    = (ang > 1e-8);
    qs     = 1.0 - 0.125 * ang2;
    scale  = 0.5 - ang2 / 48.0;
    if any(big)
        half_b    = 0.5 * ang(big);
        qs(big)   = cos(half_b);
        scale(big) = sin(half_b) ./ ang(big);
    end
    dQ = [qs; Dtheta .* scale];
end

function dq = grp_to_quat_single(dp, a_mrp, f_mrp)
% GRP_TO_QUAT_SINGLE Exact inverse Generalized Rodrigues Parameter map
% (Crassidis & Markley 2003) from 3x1 dp to scalar-first unit quaternion.
    p2   = dp(1)*dp(1) + dp(2)*dp(2) + dp(3)*dp(3);
    f2   = f_mrp * f_mrp;
    disc = max(0.0, f2 + (1.0 - a_mrp * a_mrp) * p2);
    dqs  = (-a_mrp * p2 + f_mrp * sqrt(disc)) / (f2 + p2);
    dqv  = ((a_mrp + dqs) / f_mrp) * dp;
    dq   = [dqs; dqv];
    dq   = dq / norm(dq);
end

function dQ = grp_to_quat_vec(dP, a_mrp, f_mrp)
% GRP_TO_QUAT_VEC Vectorized inverse GRP map from 3xN dP to 4xN unit quats.
    p2   = sum(dP .* dP, 1);
    f2   = f_mrp * f_mrp;
    disc = max(0.0, f2 + (1.0 - a_mrp * a_mrp) * p2);
    dqs  = (-a_mrp * p2 + f_mrp * sqrt(disc)) ./ (f2 + p2);
    dqv  = dP .* ((a_mrp + dqs) / f_mrp);
    dQ   = [dqs; dqv];
    dQ   = dQ ./ sqrt(sum(dQ .* dQ, 1));
end

function dP = quat_to_grp_vec(dQ, a_mrp, f_mrp)
% QUAT_TO_GRP_VEC Vectorized forward GRP map dp = f * qv / (a + qs) (4xN->3xN).
    denom = max(a_mrp + dQ(1, :), 1e-12);
    dP    = dQ(2:4, :) .* (f_mrp ./ denom);
end

function q = euler321_to_quat(eul)
% EULER321_TO_QUAT Converts 3-2-1 (ZYX) Euler angles [phi; theta; psi] [rad]
% to scalar-first unit quaternion matching Problem 2 convention.
    c1 = cos(0.5 * eul(1)); s1 = sin(0.5 * eul(1));
    c2 = cos(0.5 * eul(2)); s2 = sin(0.5 * eul(2));
    c3 = cos(0.5 * eul(3)); s3 = sin(0.5 * eul(3));
    q = [c1*c2*c3 + s1*s2*s3; ...
         s1*c2*c3 - c1*s2*s3; ...
         c1*s2*c3 + s1*c2*s3; ...
         c1*c2*s3 - s1*s2*c3];
    q = q / norm(q);
end
