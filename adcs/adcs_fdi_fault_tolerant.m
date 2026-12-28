function fdi = adcs_fdi_fault_tolerant(cfg, p1, p2, p4, p5, env)
% ADCS_FDI_FAULT_TOLERANT Magnetometer Fault Detection, Isolation (FDI),
% and Fault-Tolerant 9-State Multiplicative Extended Kalman Filter (MEKF).
%
% Self-contained module comparing an unprotected Naive 9-state MEKF against
% a Fault-Tolerant FDI-MEKF under three realistic magnetometer faults:
%   - Fault 1 ([1200, 1600] s, X-axis): +25 uT sudden bias jump
%   - Fault 2 ([2400, 2800] s, Y-axis): Stuck/frozen sensor during eclipse
%   - Fault 3 ([4200, 4600] s, Z-axis): 25 uT noise degradation spike
%
% Conventions (matching Problem 1-5 to machine precision):
%   - Scalar-first unit quaternion q = [qs; qv] (passive Orbit->Body DCM)
%   - A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
%   - A(q1 (x) q2) = A(q2) * A(q1)
%   - Multiplicative error: q_true = q_hat (x) [1; 0.5*dtheta]
%   - Measurement Jacobian wrt dtheta: +skew(A_hat * r_O)
%   - Body-to-orbit rate: w_bo = w_bi + [0; wo*cos(phi); -wo*sin(phi)]

    p       = cfg.base;
    t       = p1.t;
    num_pts = numel(t);
    t_fdi_on = 400.0;  % Gate FDI active only after initial convergence

    %% 1. Construct Corrupted Magnetometer Array & Ground-Truth Fault Mask
    Bm_faulty       = p5.Bm_p;
    true_fault_mask = false(3, num_pts);

    % Fault 1: Sudden bias step jump on X-axis
    idx1 = (t >= cfg.fault1_window(1)) & (t <= cfg.fault1_window(2));
    Bm_faulty(cfg.fault1_axis, idx1) = Bm_faulty(cfg.fault1_axis, idx1) + cfg.fault1_mag_uT;
    true_fault_mask(cfg.fault1_axis, idx1) = true;

    % Fault 2: Stuck/frozen sensor on Y-axis (occurs during Earth eclipse)
    idx2 = find((t >= cfg.fault2_window(1)) & (t <= cfg.fault2_window(2)));
    if ~isempty(idx2)
        Bm_faulty(cfg.fault2_axis, idx2) = Bm_faulty(cfg.fault2_axis, idx2(1));
        true_fault_mask(cfg.fault2_axis, idx2) = true;
    end

    % Fault 3: Noise degradation spike on Z-axis (deterministic RNG)
    idx3 = (t >= cfg.fault3_window(1)) & (t <= cfg.fault3_window(2));
    extra_std = sqrt(max(0.0, cfg.fault3_std_uT^2 - p.sigma_m^2));
    rng(cfg.rng_seed + 77, 'twister');
    Bm_faulty(cfg.fault3_axis, idx3) = Bm_faulty(cfg.fault3_axis, idx3) + ...
        extra_std * randn(1, sum(idx3));
    true_fault_mask(cfg.fault3_axis, idx3) = true;

    %% 2. Shared Initial State & Covariance (Matches 9-State MEKF)
    init_err_rad = deg2rad(cfg.mekf_init_err_deg);
    dq_init      = euler321_to_quat(init_err_rad(1), init_err_rad(2), init_err_rad(3));
    q0           = quat_mult(p2.q(:, 1), dq_init);
    q0           = q0 / norm(q0);

    P0 = diag([ ...
        repmat(deg2rad(cfg.mekf_P0_att_deg)^2, 1, 3), ...
        repmat(cfg.mekf_P0_bg^2, 1, 3), ...
        repmat(cfg.mekf_P0_bm^2, 1, 3) ]);

    H_uT_all = p4.H * p.T_to_uT;

    %% 3. Run Naive MEKF and Fault-Tolerant FDI-MEKF on Identical Faulty Data
    naive_res = run_mekf_fdi_pass(cfg, t, H_uT_all, Bm_faulty, env, p2.q, ...
        q0, P0, t_fdi_on, false);
    ft_res    = run_mekf_fdi_pass(cfg, t, H_uT_all, Bm_faulty, env, p2.q, ...
        q0, P0, t_fdi_on, true);

    %% 4. Quantitative FDI & Pointing Performance Metrics
    detected_fault_mask = ft_res.detected_fault_mask;
    active_mask         = (t >= t_fdi_on);
    any_true_fault      = any(true_fault_mask, 1);
    any_det_fault       = any(detected_fault_mask, 1);

    % Detection delay [s] for each fault (first detection on faulty axis in window)
    fault_windows = [cfg.fault1_window; cfg.fault2_window; cfg.fault3_window];
    fault_axes    = [cfg.fault1_axis, cfg.fault2_axis, cfg.fault3_axis];
    detect_delays_s = nan(1, 3);
    for f = 1:3
        idx_f    = find((t >= fault_windows(f, 1)) & (t <= fault_windows(f, 2)));
        det_in_f = idx_f(detected_fault_mask(fault_axes(f), idx_f));
        if ~isempty(det_in_f)
            detect_delays_s(f) = t(det_in_f(1)) - fault_windows(f, 1);
        end
    end

    % Overall True Positive Rate (TPR %) during fault windows (correct axis detected)
    total_true_fault_samples = sum(true_fault_mask, 'all');
    if total_true_fault_samples > 0
        tpr_pct = 100.0 * sum(detected_fault_mask(true_fault_mask)) / total_true_fault_samples;
    else
        tpr_pct = 0.0;
    end

    % System-level False Positive Rate (FPR %) outside fault windows for t >= 400 s
    healthy_active = active_mask & ~any_true_fault;
    if any(healthy_active)
        fpr_pct = 100.0 * sum(any_det_fault & healthy_active) / sum(healthy_active);
    else
        fpr_pct = 0.0;
    end

    % Axis-isolation accuracy (% exact 3-axis isolation among detected fault steps)
    det_during_fault = any_true_fault & any_det_fault;
    if any(det_during_fault)
        exact_axis_match  = all(detected_fault_mask(:, det_during_fault) == ...
            true_fault_mask(:, det_during_fault), 1);
        isolation_acc_pct = 100.0 * mean(exact_axis_match);
    else
        isolation_acc_pct = 0.0;
    end

    % Pointing error comparison
    naive_rms_fault_deg = sqrt(mean(naive_res.err_deg(any_true_fault).^2));
    ft_rms_fault_deg    = sqrt(mean(ft_res.err_deg(any_true_fault).^2));
    naive_max_deg       = max(naive_res.err_deg(active_mask));
    ft_max_deg          = max(ft_res.err_deg(active_mask));

    % Final magnetometer bias estimation error [uT]
    bm_true                    = p.b;
    final_bm_err_naive_uT      = naive_res.bm_hat(:, end) - bm_true;
    final_bm_err_ft_uT         = ft_res.bm_hat(:, end) - bm_true;
    final_bm_err_naive_norm_uT = norm(final_bm_err_naive_uT);
    final_bm_err_ft_norm_uT    = norm(final_bm_err_ft_uT);

    %% 5. Pack Output Struct
    fdi.t                          = t;
    fdi.Bm_faulty                  = Bm_faulty;
    fdi.true_fault_mask            = true_fault_mask;
    fdi.detected_fault_mask        = detected_fault_mask;
    fdi.nis_naive                  = naive_res.nis;
    fdi.nis_ft                     = ft_res.nis;
    fdi.chi2_thresh                = cfg.fdi_chi2_thresh;
    fdi.z_norm_ft                  = ft_res.z_norm;
    fdi.err_naive_deg              = naive_res.err_deg;
    fdi.err_ft_deg                 = ft_res.err_deg;
    fdi.bm_hat_naive               = naive_res.bm_hat;
    fdi.bm_hat_ft                  = ft_res.bm_hat;
    fdi.detect_delays_s            = detect_delays_s;
    fdi.tpr_pct                    = tpr_pct;
    fdi.fpr_pct                    = fpr_pct;
    fdi.isolation_acc_pct          = isolation_acc_pct;
    fdi.naive_rms_fault_deg        = naive_rms_fault_deg;
    fdi.ft_rms_fault_deg           = ft_rms_fault_deg;
    fdi.naive_max_deg              = naive_max_deg;
    fdi.ft_max_deg                 = ft_max_deg;
    fdi.final_bm_err_naive_uT      = final_bm_err_naive_uT;
    fdi.final_bm_err_ft_uT         = final_bm_err_ft_uT;
    fdi.final_bm_err_naive_norm_uT = final_bm_err_naive_norm_uT;
    fdi.final_bm_err_ft_norm_uT    = final_bm_err_ft_norm_uT;
end

%% ========================================================================
%  LOCAL HELPER: Self-Contained 9-State MEKF / Fault-Tolerant FDI-MEKF Pass
% =========================================================================
function res = run_mekf_fdi_pass(cfg, t, H_uT_all, Bm_meas, env, q_true, ...
    q0, P0, t_fdi_on, enable_fdi)

    p       = cfg.base;
    dt      = p.dt;
    wo      = p.w_orbit;
    num_pts = numel(t);

    I3 = eye(3);
    Z3 = zeros(3);
    I9 = eye(9);

    % Measurement noise covariances
    R_m = (p.sigma_m^2) * I3;
    R_s = (cfg.sun_sigma_rad^2) * I3;

    % Discrete-time process noise covariance Q_d for [dtheta; d_bg; d_bm]
    q_g  = cfg.mekf_q_gyro;
    q_bg = cfg.mekf_q_bg;
    q_bm = cfg.mekf_q_bm;
    Q_d  = zeros(9, 9);
    Q_d(1:3, 1:3) = (q_g * dt + (1.0 / 3.0) * q_bg * dt^3) * I3;
    Q_d(1:3, 4:6) = (-0.5 * q_bg * dt^2) * I3;
    Q_d(4:6, 1:3) = (-0.5 * q_bg * dt^2) * I3;
    Q_d(4:6, 4:6) = (q_bg * dt) * I3;
    Q_d(7:9, 7:9) = (q_bm * dt) * I3;

    % FDI detector parameters and sliding-window ring buffers
    win_len       = cfg.fdi_win_len;
    inv_win_len   = 1.0 / win_len;
    stuck_len     = min(10, win_len);
    inv_stuck_len = 1.0 / stuck_len;
    inv_stuck_dof = 1.0 / max(1, stuck_len - 1);
    stuck_thresh  = 0.05 * p.sigma_m;
    z_thresh      = cfg.fdi_axis_z_thresh;
    z_strong      = 4.5;
    var_hi        = cfg.fdi_win_var_hi;
    r_inflate     = cfg.fdi_r_inflate;
    sun_stride    = cfg.mekf_sun_stride;

    z2_buf   = ones(3, win_len);
    bm_buf   = repmat(Bm_meas(:, 1), 1, stuck_len);
    cooldown = zeros(3, 1);

    % Preallocate outputs
    err_deg             = zeros(1, num_pts);
    bm_hat_hist         = zeros(3, num_pts);
    nis_hist            = zeros(1, num_pts);
    z_norm_hist         = zeros(3, num_pts);
    detected_fault_mask = false(3, num_pts);

    % Initial state
    q_hat  = q0;
    bg_hat = zeros(3, 1);
    bm_hat = zeros(3, 1);
    P      = P0;

    % Evaluate initial step (k = 1) telemetry
    A_hat      = quat_to_dcm(q_hat);
    b_pred     = A_hat * H_uT_all(:, 1);
    nu_1       = Bm_meas(:, 1) - (b_pred + bm_hat);
    H_m_1      = [skew_mat(b_pred), Z3, I3];
    S_1        = H_m_1 * P * H_m_1' + R_m;
    S_1        = 0.5 * (S_1 + S_1');
    nis_hist(1)       = max(nu_1' * (S_1 \ nu_1), 1e-12);
    z_norm_hist(:, 1) = nu_1 ./ sqrt(max(diag(S_1), 1e-12));
    err_deg(1)        = quat_err_deg(q_hat, q_true(:, 1));
    bm_hat_hist(:, 1) = bm_hat;

    % Extract sensor trajectories for fast indexing
    w_gyro_meas   = env.w_gyro_meas;
    sun_orb       = env.sun_orb;
    sun_body_meas = env.sun_body_meas;
    in_sunlight   = env.in_sunlight;

    for k = 2:num_pts
        %% A. Time Update (Propagation from k-1 to k)
        A_prev   = quat_to_dcm(q_hat);
        phi_hat  = atan2(A_prev(2, 3), A_prev(3, 3));
        w_bi_hat = w_gyro_meas(:, k - 1) - bg_hat;
        w_bo_hat = w_bi_hat + [0.0; wo * cos(phi_hat); -wo * sin(phi_hat)];

        q_hat = quat_propagate(q_hat, w_bo_hat, dt);

        A_c = [ -skew_mat(w_bo_hat), -I3, Z3; ...
                 Z3,                  Z3, Z3; ...
                 Z3,                  Z3, Z3 ];
        A_c_dt = A_c * dt;
        F      = I9 + A_c_dt + 0.5 * (A_c_dt * A_c_dt);
        P      = F * P * F' + Q_d;
        P      = 0.5 * (P + P');

        %% B. Magnetometer Innovation, NIS & Per-Axis FDI Check
        A_hat  = quat_to_dcm(q_hat);
        b_pred = A_hat * H_uT_all(:, k);
        nu_m   = Bm_meas(:, k) - (b_pred + bm_hat);
        H_m    = [skew_mat(b_pred), Z3, I3];

        S_nom = H_m * P * H_m' + R_m;
        S_nom = 0.5 * (S_nom + S_nom');

        nis_val = max(nu_m' * (S_nom \ nu_m), 1e-12);
        z_vec   = nu_m ./ sqrt(max(diag(S_nom), 1e-12));

        nis_hist(k)       = nis_val;
        z_norm_hist(:, k) = z_vec;

        % Update sliding-window buffers
        win_idx   = mod(k - 1, win_len) + 1;
        stuck_idx = mod(k - 1, stuck_len) + 1;
        z2_buf(:, win_idx)  = z_vec .* z_vec;
        bm_buf(:, stuck_idx) = Bm_meas(:, k);

        % Per-axis fault detection & isolation (gated off during warm-up)
        isolated = false(3, 1);
        if enable_fdi && (t(k) >= t_fdi_on)
            for ax = 1:3
                cond_z   = abs(z_vec(ax)) > z_thresh;
                cond_var = (sum(z2_buf(ax, :)) * inv_win_len) > var_hi;

                row_bm     = bm_buf(ax, :);
                bm_mean    = sum(row_bm) * inv_stuck_len;
                bm_diff    = row_bm - bm_mean;
                bm_std     = sqrt((bm_diff * bm_diff') * inv_stuck_dof);
                cond_stuck = bm_std < stuck_thresh;

                if (abs(z_vec(ax)) > z_strong) || cond_var || cond_stuck
                    cooldown(ax) = 3;
                elseif cooldown(ax) > 0
                    cooldown(ax) = cooldown(ax) - 1;
                end

                isolated(ax) = cond_z || cond_var || cond_stuck || (cooldown(ax) > 0);
            end
            detected_fault_mask(:, k) = isolated;
        end

        %% C. Magnetometer Measurement Update (Adaptive R + Joseph Form)
        R_eff = R_m;
        if enable_fdi
            for ax = 1:3
                if isolated(ax)
                    R_eff(ax, ax) = r_inflate * R_m(ax, ax);
                end
            end
        end

        S_eff = H_m * P * H_m' + R_eff;
        S_eff = 0.5 * (S_eff + S_eff');
        K_m   = (P * H_m') / S_eff;
        dx_m  = K_m * nu_m;

        q_hat  = quat_update_err(q_hat, dx_m(1:3));
        bg_hat = bg_hat + dx_m(4:6);
        bm_hat = bm_hat + dx_m(7:9);

        I_KH_m = I9 - K_m * H_m;
        P      = I_KH_m * P * I_KH_m' + K_m * R_eff * K_m';
        P      = 0.5 * (P + P');

        %% D. Digital Sun Sensor Measurement Update (1 Hz in Sunlight)
        if in_sunlight(k) && (mod(k - 1, sun_stride) == 0)
            y_s = sun_body_meas(:, k);
            if ~any(isnan(y_s))
                A_hat  = quat_to_dcm(q_hat);
                s_pred = A_hat * sun_orb(:, k);
                nu_s   = y_s - s_pred;
                H_s    = [skew_mat(s_pred), Z3, Z3];

                S_s   = H_s * P * H_s' + R_s;
                S_s   = 0.5 * (S_s + S_s');
                K_s   = (P * H_s') / S_s;
                dx_s  = K_s * nu_s;

                q_hat  = quat_update_err(q_hat, dx_s(1:3));
                bg_hat = bg_hat + dx_s(4:6);
                bm_hat = bm_hat + dx_s(7:9);

                I_KH_s = I9 - K_s * H_s;
                P      = I_KH_s * P * I_KH_s' + K_s * R_s * K_s';
                P      = 0.5 * (P + P');
            end
        end

        %% E. Record Step Outputs
        err_deg(k)        = quat_err_deg(q_hat, q_true(:, k));
        bm_hat_hist(:, k) = bm_hat;
    end

    res.err_deg             = err_deg;
    res.bm_hat              = bm_hat_hist;
    res.nis                 = nis_hist;
    res.z_norm              = z_norm_hist;
    res.detected_fault_mask = detected_fault_mask;
end

%% ========================================================================
%  LOCAL QUATERNION & DCM MATH HELPERS (Scalar-First Passive Convention)
% =========================================================================
function S = skew_mat(v)
    S = [  0.0,  -v(3),  v(2); ...
          v(3),   0.0,  -v(1); ...
         -v(2),  v(1),   0.0 ];
end

function A = quat_to_dcm(q)
    qs = q(1);
    qv = q(2:4);
    A  = (qs * qs - (qv' * qv)) * eye(3) + 2.0 * (qv * qv') - 2.0 * qs * skew_mat(qv);
end

function q = euler321_to_quat(phi, theta, psi)
    c1 = cos(0.5 * phi);   s1 = sin(0.5 * phi);
    c2 = cos(0.5 * theta); s2 = sin(0.5 * theta);
    c3 = cos(0.5 * psi);   s3 = sin(0.5 * psi);
    q  = [ c1*c2*c3 + s1*s2*s3; ...
           s1*c2*c3 - c1*s2*s3; ...
           c1*s2*c3 + s1*c2*s3; ...
           c1*c2*s3 - s1*s2*c3 ];
    q  = q / norm(q);
end

function qp = quat_mult(q1, q2)
    s1 = q1(1); v1 = q1(2:4);
    s2 = q2(1); v2 = q2(2:4);
    qp = [ s1*s2 - (v1' * v2); ...
           s1*v2 + s2*v1 + [ v1(2)*v2(3) - v1(3)*v2(2); ...
                             v1(3)*v2(1) - v1(1)*v2(3); ...
                             v1(1)*v2(2) - v1(2)*v2(1) ] ];
end

function q_next = quat_propagate(q, w_bo, dt)
    w_norm = norm(w_bo);
    ang    = w_norm * dt;
    if ang > 1e-12
        dq = [cos(0.5 * ang); (w_bo / w_norm) * sin(0.5 * ang)];
    else
        dq = [1.0; 0.5 * w_bo * dt];
    end
    q_next = quat_mult(q, dq);
    q_next = q_next / norm(q_next);
    if (q' * q_next) < 0.0
        q_next = -q_next;
    end
end

function q_upd = quat_update_err(q, dtheta)
    ang = norm(dtheta);
    if ang > 1e-12
        dq = [cos(0.5 * ang); (dtheta / ang) * sin(0.5 * ang)];
    else
        dq = [1.0; 0.5 * dtheta];
    end
    q_upd = quat_mult(q, dq);
    q_upd = q_upd / norm(q_upd);
    if (q' * q_upd) < 0.0
        q_upd = -q_upd;
    end
end

function err_deg = quat_err_deg(q_hat, q_true)
    q_hat_conj = [q_hat(1); -q_hat(2:4)];
    dq         = quat_mult(q_hat_conj, q_true);
    err_deg    = rad2deg(2.0 * atan2(norm(dq(2:4)), abs(dq(1))));
end
