function st = adcs_static_estimators(cfg, p1, p2, p4, p5, env)
% ADCS_STATIC_ESTIMATORS Single-frame static attitude determination over a
% full LEO orbit using TRIAD (calibrated & raw biased magnetometer) and
% QUEST / Davenport q-method (exact 4x4 K-matrix maximum eigenvector).
%
% Conventions (matched to Problem 1-5):
%   - Scalar-first unit quaternion q = [q1; q2; q3; q4] = [qs; qv]
%   - Passive Orbit->Body DCM:
%       A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
%       v_B  = A(q) * v_O
%   - During Earth eclipse (env.in_eclipse == true), static two-vector
%     attitude determination is unobservable; outputs are set to NaN.
%
% Inputs:
%   cfg - ADCS configuration struct from adcs_config
%   p1  - Problem 1 attitude dynamics struct
%   p2  - Problem 2 unit quaternion truth struct
%   p4  - Problem 4 magnetic field model struct
%   p5  - Problem 5 magnetometer measurement struct
%   env - Space environment & multi-sensor struct from adcs_space_environment
%
% Output struct st fields:
%   t, q_triad (4xN), err_triad_deg (1xN), err_triad_raw_deg (1xN),
%   q_quest (4xN), err_quest_deg (1xN), triad_rms_deg, triad_raw_rms_deg,
%   quest_rms_deg, triad_time_s, quest_time_s, eclipse_pct

    t         = p1.t;
    num_pts   = numel(t);
    q_true    = p2.q;
    H_o       = p4.H_o;
    Bm_p      = p5.Bm_p;
    b_mag     = cfg.base.b;
    sun_orb   = env.sun_orb;
    sun_meas  = env.sun_body_meas;
    in_sun    = env.in_sunlight;
    in_ecl    = env.in_eclipse;

    % Optimal Wahba weights for QUEST / Davenport q-method
    w_s_raw = 1.0 / (cfg.sun_sigma_rad^2);
    w_m_raw = 1.0 / ((cfg.base.sigma_m / 35.0)^2);
    w_sum   = w_s_raw + w_m_raw;
    w_s     = w_s_raw / w_sum;
    w_m     = w_m_raw / w_sum;

    % Preallocate outputs (NaN in eclipse)
    q_triad           = nan(4, num_pts);
    q_quest           = nan(4, num_pts);
    err_triad_deg     = nan(1, num_pts);
    err_triad_raw_deg = nan(1, num_pts);
    err_quest_deg     = nan(1, num_pts);

    %% 1. Calibrated TRIAD (Primary: Digital Sun Sensor, Secondary: Bias-Corrected Mag)
    t_triad_start = tic;
    q_prev = zeros(4, 1);
    has_prev = false;

    for k = 1:num_pts
        if ~in_sun(k)
            continue;
        end

        s_b = sun_meas(:, k);
        s_o = sun_orb(:, k);

        b_corr = Bm_p(:, k) - b_mag;
        b_corr_norm = norm(b_corr);
        if b_corr_norm < 1e-12
            continue;
        end
        b_b = b_corr / b_corr_norm;
        b_o = H_o(:, k);

        [A_tr, valid] = triad_dcm(s_b, b_b, s_o, b_o);
        if ~valid
            continue;
        end

        qk = dcm_to_quat(A_tr);
        if ~has_prev
            if qk(1) < 0
                qk = -qk;
            end
            has_prev = true;
        elseif dot(qk, q_prev) < 0
            qk = -qk;
        end
        q_prev = qk;
        q_triad(:, k) = qk;
    end
    triad_time_s = toc(t_triad_start);

    %% 2. Uncalibrated TRIAD (Raw Biased Magnetometer for Comparison)
    for k = 1:num_pts
        if ~in_sun(k)
            continue;
        end

        s_b = sun_meas(:, k);
        s_o = sun_orb(:, k);

        b_raw = Bm_p(:, k);
        b_raw_norm = norm(b_raw);
        if b_raw_norm < 1e-12
            continue;
        end
        b_b = b_raw / b_raw_norm;
        b_o = H_o(:, k);

        [A_raw, valid] = triad_dcm(s_b, b_b, s_o, b_o);
        if ~valid
            continue;
        end

        q_raw = dcm_to_quat(A_raw);
        err_triad_raw_deg(k) = quat_err_deg(q_raw, q_true(:, k));
    end

    %% 3. QUEST / Davenport q-Method (Exact 4x4 K-Matrix Maximum Eigenvector)
    % Maximizes Wahba gain g(A) = w_s*(s_B'*A*s_O) + w_m*(b_B'*A*b_O) = tr(A*B')
    % where B = w_s*(s_B*s_O') + w_m*(b_B*b_O').
    % For passive scalar-first A(q) = (qs^2 - qv'*qv)*I + 2*qv*qv' - 2*qs*skew(qv):
    %   g(q) = q' * K * q, with
    %   K = [sigma, Z'; Z, S - sigma*I3]
    %   sigma = tr(B), S = B + B', Z = [B(2,3)-B(3,2); B(3,1)-B(1,3); B(1,2)-B(2,1)].
    I3 = eye(3);
    t_quest_start = tic;
    q_prev = zeros(4, 1);
    has_prev = false;

    for k = 1:num_pts
        if ~in_sun(k)
            continue;
        end

        s_b = sun_meas(:, k);
        s_o = sun_orb(:, k);

        b_corr = Bm_p(:, k) - b_mag;
        b_corr_norm = norm(b_corr);
        if b_corr_norm < 1e-12
            continue;
        end
        b_b = b_corr / b_corr_norm;
        b_o = H_o(:, k);

        B = w_s * (s_b * s_o') + w_m * (b_b * b_o');
        sigma = B(1, 1) + B(2, 2) + B(3, 3);
        S = B + B';
        Z = [B(2, 3) - B(3, 2); ...
             B(3, 1) - B(1, 3); ...
             B(1, 2) - B(2, 1)];

        K = [sigma, Z'; ...
             Z,     S - sigma * I3];

        [V, d] = eig(K, 'vector');
        [~, idx_max] = max(real(d));
        qk = real(V(:, idx_max));
        qk = qk / norm(qk);

        if ~has_prev
            if qk(1) < 0
                qk = -qk;
            end
            has_prev = true;
        elseif dot(qk, q_prev) < 0
            qk = -qk;
        end
        q_prev = qk;
        q_quest(:, k) = qk;
    end
    quest_time_s = toc(t_quest_start);

    %% 4. Evaluate 3D Attitude Estimation Errors & Summary Metrics
    for k = 1:num_pts
        if ~isnan(q_triad(1, k))
            err_triad_deg(k) = quat_err_deg(q_triad(:, k), q_true(:, k));
        end
        if ~isnan(q_quest(1, k))
            err_quest_deg(k) = quat_err_deg(q_quest(:, k), q_true(:, k));
        end
    end

    valid_triad = ~isnan(err_triad_deg);
    valid_raw   = ~isnan(err_triad_raw_deg);
    valid_quest = ~isnan(err_quest_deg);

    triad_rms_deg     = sqrt(mean(err_triad_deg(valid_triad).^2));
    triad_raw_rms_deg = sqrt(mean(err_triad_raw_deg(valid_raw).^2));
    quest_rms_deg     = sqrt(mean(err_quest_deg(valid_quest).^2));
    eclipse_pct       = 100.0 * mean(in_ecl);

    %% 5. Pack Output Struct
    st.t                 = t;
    st.q_triad           = q_triad;
    st.err_triad_deg     = err_triad_deg;
    st.err_triad_raw_deg = err_triad_raw_deg;
    st.q_quest           = q_quest;
    st.err_quest_deg     = err_quest_deg;
    st.triad_rms_deg     = triad_rms_deg;
    st.triad_raw_rms_deg = triad_raw_rms_deg;
    st.quest_rms_deg     = quest_rms_deg;
    st.triad_time_s      = triad_time_s;
    st.quest_time_s      = quest_time_s;
    st.eclipse_pct       = eclipse_pct;
end

%% Local Helper Functions

function [A, valid] = triad_dcm(v1_b, v2_b, v1_o, v2_o)
% TRIAD_DCM Builds passive Orbit->Body DCM A = M_b * M_o' from primary
% (v1) and secondary (v2) unit vectors.
    c_b = cross3(v1_b, v2_b);
    n_b = norm(c_b);
    c_o = cross3(v1_o, v2_o);
    n_o = norm(c_o);

    if n_b < 1e-10 || n_o < 1e-10
        A = nan(3, 3);
        valid = false;
        return;
    end

    t1_b = v1_b;
    t2_b = c_b / n_b;
    t3_b = cross3(t1_b, t2_b);

    t1_o = v1_o;
    t2_o = c_o / n_o;
    t3_o = cross3(t1_o, t2_o);

    A = [t1_b, t2_b, t3_b] * [t1_o, t2_o, t3_o]';
    valid = true;
end

function c = cross3(a, b)
% CROSS3 Fast 3x1 cross product without dimension-check overhead.
    c = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end

function q = dcm_to_quat(A)
% DCM_TO_QUAT Shepperd's method converting passive Orbit->Body DCM A(q) to
% scalar-first unit quaternion q = [q1; q2; q3; q4] matching Problem 2 convention.
    tr = A(1, 1) + A(2, 2) + A(3, 3);
    d = [tr, A(1, 1), A(2, 2), A(3, 3)];
    [~, idx] = max(d);

    q = zeros(4, 1);
    switch idx
        case 1
            s = 0.5 * sqrt(max(0.0, 1.0 + tr));
            inv4s = 0.25 / s;
            q(1) = s;
            q(2) = (A(2, 3) - A(3, 2)) * inv4s;
            q(3) = (A(3, 1) - A(1, 3)) * inv4s;
            q(4) = (A(1, 2) - A(2, 1)) * inv4s;
        case 2
            s = 0.5 * sqrt(max(0.0, 1.0 + A(1, 1) - A(2, 2) - A(3, 3)));
            inv4s = 0.25 / s;
            q(2) = s;
            q(1) = (A(2, 3) - A(3, 2)) * inv4s;
            q(3) = (A(1, 2) + A(2, 1)) * inv4s;
            q(4) = (A(3, 1) + A(1, 3)) * inv4s;
        case 3
            s = 0.5 * sqrt(max(0.0, 1.0 - A(1, 1) + A(2, 2) - A(3, 3)));
            inv4s = 0.25 / s;
            q(3) = s;
            q(1) = (A(3, 1) - A(1, 3)) * inv4s;
            q(2) = (A(1, 2) + A(2, 1)) * inv4s;
            q(4) = (A(2, 3) + A(3, 2)) * inv4s;
        otherwise
            s = 0.5 * sqrt(max(0.0, 1.0 - A(1, 1) - A(2, 2) + A(3, 3)));
            inv4s = 0.25 / s;
            q(4) = s;
            q(1) = (A(1, 2) - A(2, 1)) * inv4s;
            q(2) = (A(3, 1) + A(1, 3)) * inv4s;
            q(3) = (A(2, 3) + A(3, 2)) * inv4s;
    end
    q = q / norm(q);
end

function err_deg = quat_err_deg(q_est, q_true)
% QUAT_ERR_DEG Exact sign-invariant 3D rotation angle error [deg] between
% scalar-first unit quaternions q_est and q_true via atan2.
    % qe = conj(q_est) (x) q_true
    qs = q_est(1)*q_true(1) + q_est(2)*q_true(2) + ...
         q_est(3)*q_true(3) + q_est(4)*q_true(4);
    qv = [ q_est(1)*q_true(2) - q_est(2)*q_true(1) - q_est(3)*q_true(4) + q_est(4)*q_true(3); ...
           q_est(1)*q_true(3) + q_est(2)*q_true(4) - q_est(3)*q_true(1) - q_est(4)*q_true(2); ...
           q_est(1)*q_true(4) - q_est(2)*q_true(3) + q_est(3)*q_true(2) - q_est(4)*q_true(1)];
    err_deg = rad2deg(2.0 * atan2(norm(qv), abs(qs)));
end
