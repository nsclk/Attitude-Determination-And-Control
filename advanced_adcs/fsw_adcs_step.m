function [q_hat, bg_hat, bm_hat, P_next, fsw_mode, T_rw_cmd, m_mtq_cmd, ...
          nis_mag, fault_flags, att_err_cov_deg] = fsw_adcs_step( ...
    t_s, dt, ...
    q_prev, bg_prev, bm_prev, P_prev, ...
    B_meas_uT, H_orb_uT, ...
    sun_meas, sun_orb, sun_valid, ...
    q_st_meas, st_valid, ...
    w_gyro_meas, h_rw_meas, ...
    mode_cmd, ...
    J_diag, w_orbit, t_switch_s, ...
    sigma_m_uT, sigma_sun_rad, sigma_st_xy_rad, sigma_st_z_rad, ...
    fdi_z_thresh, fdi_r_inflate, ...
    bdot_gain, pd_kp, pd_kd, dump_gain, rw_T_max, rw_h_max, mtq_m_max)
%#codegen
% FSW_ADCS_STEP Pure-functional, malloc-free, fixed-size double flight
% software core for 1U LEO CubeSat ADCS (MATLAB Coder / Embedded Coder
% ANSI C99 and Simulink MATLAB Function block compatible).
%
% Implements per control cycle:
%   1. 9-state MEKF (attitude dtheta, gyro bias bg, mag bias bm) with exact
%      3D LVLH propagation (singularity-free over all SO(3) orientations)
%   2. Multi-sensor Joseph-form measurement fusion:
%      - Digital Sun Sensor (outside eclipse)
%      - -Z_B Zenith Star Tracker (arcsec multiplicative quaternion residual)
%      - 3-axis Magnetometer with chi-square NIS & per-axis FDI isolation
%   3. Autonomous Mode Manager & Fault-Tolerant Active Control:
%      - Mode 1: Critically-damped magnetorquer B-dot detumbling
%      - Mode 2: 3-axis quaternion PD + gyroscopic decoupling on Reaction
%                Wheels with saturation protection + continuous MTQ dumping
%
% Conventions (100% matched to Problem 1-5 & Phase 2 ADCS):
%   - Scalar-first unit quaternion q = [qs; qv] (passive Orbit->Body DCM)
%   - A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
%   - A(q1 (x) q2) = A(q2) * A(q1)
%   - Small multiplicative error: q_true = q_hat (x) [1; 0.5*dtheta]
%   - Star Tracker residual: nu_st = 2 * vec(conj(q_hat) (x) q_st_meas)
%     (sign-corrected so q_err(1) >= 0) => H_st = [I3, 0, 0]

    %% Fixed-Size Constants
    I3 = eye(3);
    I9 = eye(9);
    RAD2DEG = 180.0 / pi;

    % Discrete MEKF process noise densities (matched to adcs_config.m)
    q_g  = 6.25e-8;   % (2.5e-4)^2 [rad^2/s]
    q_bg = 4.0e-12;   % (2.0e-6)^2 [rad^2/s^3]
    q_bm = 1.0e-8;    % (1.0e-4)^2 [uT^2/s]

    %% 1. State Initialization & Exact 3D LVLH Time Update
    q_cur  = quat_normalize(q_prev);
    bg_cur = bg_prev;
    bm_cur = bm_prev;
    P      = 0.5 * (P_prev + P_prev');

    w_bi_pred = w_gyro_meas - bg_cur;
    A_prev    = quat_to_dcm(q_cur);
    w_bo_pred = w_bi_pred + w_orbit * A_prev(:, 2);

    % Exact exponential quaternion propagation
    q_cur = quat_mul(q_cur, rotvec_to_quat(w_bo_pred * dt));
    q_cur = quat_normalize(q_cur);

    % 2nd-order discrete state transition matrix F = I + Ac*dt + 0.5*(Ac*dt)^2
    A_c = zeros(9, 9);
    A_c(1:3, 1:3) = -skew3(w_bi_pred);
    A_c(1:3, 4:6) = -I3;

    Adt = A_c * dt;
    F   = I9 + Adt + 0.5 * (Adt * Adt);

    % Discrete-time process noise covariance Q_d
    dt2 = dt * dt;
    dt3 = dt2 * dt;
    Q_d = zeros(9, 9);
    Q_d(1:3, 1:3) = (q_g * dt + (1.0 / 3.0) * q_bg * dt3) * I3;
    Q_d(1:3, 4:6) = (-0.5 * q_bg * dt2) * I3;
    Q_d(4:6, 1:3) = (-0.5 * q_bg * dt2) * I3;
    Q_d(4:6, 4:6) = (q_bg * dt) * I3;
    Q_d(7:9, 7:9) = (q_bm * dt) * I3;

    P = F * P * F' + Q_d;
    P = 0.5 * (P + P');

    %% 2. Digital Sun Sensor Measurement Update (Bias-Free Vector, When Valid)
    if sun_valid > 0.5
        sn_meas = sqrt(sun_meas(1)*sun_meas(1) + sun_meas(2)*sun_meas(2) + sun_meas(3)*sun_meas(3));
        sn_orb  = sqrt(sun_orb(1)*sun_orb(1) + sun_orb(2)*sun_orb(2) + sun_orb(3)*sun_orb(3));
        if (sn_meas > 0.1) && (sn_orb > 0.1)
            s_meas_u = sun_meas / sn_meas;
            s_orb_u  = sun_orb / sn_orb;

            A_sun  = quat_to_dcm(q_cur);
            y_s    = A_sun * s_orb_u;
            nu_s   = s_meas_u - y_s;

            H_s = zeros(3, 9);
            H_s(1:3, 1:3) = skew3(y_s);

            R_s = (sigma_sun_rad * sigma_sun_rad) * I3;
            S_s = H_s * P * H_s' + R_s;
            S_s = 0.5 * (S_s + S_s') + 1.0e-18 * I3;

            K_s  = (P * H_s') / S_s;
            dx_s = K_s * nu_s;

            q_cur  = quat_mul(q_cur, rotvec_to_quat(dx_s(1:3)));
            q_cur  = quat_normalize(q_cur);
            bg_cur = bg_cur + dx_s(4:6);
            bm_cur = bm_cur + dx_s(7:9);

            IKH_s = I9 - K_s * H_s;
            P     = IKH_s * P * IKH_s' + K_s * R_s * K_s';
            P     = 0.5 * (P + P');
        end
    end

    %% 3. Star Tracker Measurement Update (Arcsecond Quaternion, When Valid)
    if st_valid > 0.5
        qst_norm = sqrt(q_st_meas(1)*q_st_meas(1) + q_st_meas(2)*q_st_meas(2) + ...
                        q_st_meas(3)*q_st_meas(3) + q_st_meas(4)*q_st_meas(4));
        if qst_norm > 0.1
            q_st_u = q_st_meas / qst_norm;
            q_err  = quat_mul(quat_conj(q_cur), q_st_u);
            if q_err(1) < 0.0
                q_err = -q_err;
            end
            nu_st = 2.0 * q_err(2:4);

            H_st = zeros(3, 9);
            H_st(1, 1) = 1.0;
            H_st(2, 2) = 1.0;
            H_st(3, 3) = 1.0;

            R_st = zeros(3, 3);
            R_st(1, 1) = sigma_st_xy_rad * sigma_st_xy_rad;
            R_st(2, 2) = sigma_st_xy_rad * sigma_st_xy_rad;
            R_st(3, 3) = sigma_st_z_rad  * sigma_st_z_rad;

            S_st = H_st * P * H_st' + R_st;
            S_st = 0.5 * (S_st + S_st') + 1.0e-18 * I3;

            K_st  = (P * H_st') / S_st;
            dx_st = K_st * nu_st;

            q_cur  = quat_mul(q_cur, rotvec_to_quat(dx_st(1:3)));
            q_cur  = quat_normalize(q_cur);
            bg_cur = bg_cur + dx_st(4:6);
            bm_cur = bm_cur + dx_st(7:9);

            IKH_st = I9 - K_st * H_st;
            P      = IKH_st * P * IKH_st' + K_st * R_st * K_st';
            P      = 0.5 * (P + P');
        end
    end

    %% 4. Magnetometer Update with Chi-Square NIS & Per-Axis FDI Isolation
    A_mag       = quat_to_dcm(q_cur);
    B_pred_body = A_mag * H_orb_uT;
    nu_m        = B_meas_uT - (B_pred_body + bm_cur);

    H_m = zeros(3, 9);
    H_m(1:3, 1:3) = skew3(B_pred_body);
    H_m(1:3, 7:9) = I3;

    R_m = (sigma_m_uT * sigma_m_uT) * I3;
    S_m = H_m * P * H_m' + R_m;
    S_m = 0.5 * (S_m + S_m') + 1.0e-12 * I3;

    nis_raw = nu_m' * (S_m \ nu_m);
    if nis_raw < 0.0
        nis_mag = 0.0;
    else
        nis_mag = nis_raw;
    end

    % Per-axis innovation gating active after initial convergence (t >= 300 s)
    fault_flags = zeros(3, 1);
    R_m_eff     = R_m;
    if t_s >= 300.0
        for ax = 1:3
            s_ii = S_m(ax, ax);
            if s_ii < 1.0e-12
                s_ii = 1.0e-12;
            end
            z_ax = abs(nu_m(ax)) / sqrt(s_ii);
            if z_ax > fdi_z_thresh
                fault_flags(ax) = 1.0;
                R_m_eff(ax, ax) = fdi_r_inflate * R_m(ax, ax);
            end
        end
    end

    S_m_eff = H_m * P * H_m' + R_m_eff;
    S_m_eff = 0.5 * (S_m_eff + S_m_eff') + 1.0e-12 * I3;

    K_m  = (P * H_m') / S_m_eff;
    dx_m = K_m * nu_m;

    q_cur  = quat_mul(q_cur, rotvec_to_quat(dx_m(1:3)));
    q_cur  = quat_normalize(q_cur);
    bg_cur = bg_cur + dx_m(4:6);
    bm_cur = bm_cur + dx_m(7:9);

    IKH_m = I9 - K_m * H_m;
    P     = IKH_m * P * IKH_m' + K_m * R_m_eff * K_m';

    %% 5. Finalize Posterior Estimation Outputs
    if (q_cur(1)*q_prev(1) + q_cur(2)*q_prev(2) + ...
        q_cur(3)*q_prev(3) + q_cur(4)*q_prev(4)) < 0.0
        q_cur = -q_cur;
    end

    q_hat  = q_cur;
    bg_hat = bg_cur;
    bm_hat = bm_cur;
    P_next = 0.5 * (P + P');

    p_att_trace = P_next(1, 1) + P_next(2, 2) + P_next(3, 3);
    if p_att_trace < 0.0
        p_att_trace = 0.0;
    end
    att_err_cov_deg = RAD2DEG * sqrt(p_att_trace);

    %% 6. Autonomous Mode Manager & Fault-Tolerant Active Control
    if mode_cmd > 0.5
        fsw_mode = mode_cmd;
    elseif t_s < (t_switch_s - 1.0e-9)
        fsw_mode = 1.0;
    else
        fsw_mode = 2.0;
    end

    A_hat    = quat_to_dcm(q_hat);
    w_bi_hat = w_gyro_meas - bg_hat;

    % Fault-tolerant body magnetic field estimate [T]:
    % use calibrated magnetometer when healthy, fall back to A_hat*H_orb on fault
    if (fault_flags(1) > 0.5) || (fault_flags(2) > 0.5) || (fault_flags(3) > 0.5)
        B_b_T = (A_hat * H_orb_uT) * 1.0e-6;
    else
        B_b_T = (B_meas_uT - bm_hat) * 1.0e-6;
    end

    B2 = B_b_T(1)*B_b_T(1) + B_b_T(2)*B_b_T(2) + B_b_T(3)*B_b_T(3);
    if B2 < 1.0e-12
        B2 = 1.0e-12;
    end

    if fsw_mode < 1.5
        % Mode 1: B-Dot Magnetorquer Detumbling (Reaction Wheels Idle)
        T_rw_cmd = zeros(3, 1);

        J_min = J_diag(1);
        if J_diag(2) < J_min
            J_min = J_diag(2);
        end
        if J_diag(3) < J_min
            J_min = J_diag(3);
        end

        k_cap = 3.0 * w_orbit * J_min;
        if bdot_gain < k_cap
            k_eff = bdot_gain;
        else
            k_eff = k_cap;
        end

        m_raw     = (k_eff / B2) * cross3(w_bi_hat, B_b_T);
        m_mtq_cmd = clamp3(m_raw, -mtq_m_max, mtq_m_max);
    else
        % Mode 2: 3-Axis Nadir Pointing Quaternion PD (RW) + MTQ Momentum Dumping
        if q_hat(1) >= 0.0
            sgn = 1.0;
        else
            sgn = -1.0;
        end
        e_q      = sgn * q_hat(2:4);
        w_bo_est = w_bi_hat + w_orbit * A_hat(:, 2);

        H_tot      = J_diag .* w_bi_hat + h_rw_meas;
        gyro_term  = cross3(w_bi_hat, H_tot);
        T_ctrl_des = -pd_kp * e_q - pd_kd * w_bo_est + gyro_term;
        T_rw_cmd   = clamp3(-T_ctrl_des, -rw_T_max, rw_T_max);

        % Enforce per-axis reaction wheel momentum saturation guard
        for ax = 1:3
            if ((h_rw_meas(ax) >= rw_h_max) && (T_rw_cmd(ax) > 0.0)) || ...
               ((h_rw_meas(ax) <= -rw_h_max) && (T_rw_cmd(ax) < 0.0))
                T_rw_cmd(ax) = 0.0;
            end
        end

        m_raw     = (dump_gain / B2) * cross3(h_rw_meas, B_b_T);
        m_mtq_cmd = clamp3(m_raw, -mtq_m_max, mtq_m_max);
    end
end

%% ========================================================================
%  LOCAL FIXED-SIZE CODEGEN-SAFE HELPER FUNCTIONS
% =========================================================================

function S = skew3(v)
% SKEW3 3x3 skew-symmetric cross-product matrix [v]_x.
    S = [  0.0,  -v(3),  v(2); ...
          v(3),   0.0,  -v(1); ...
         -v(2),  v(1),   0.0];
end

function c = cross3(a, b)
% CROSS3 Fixed-size 3x1 vector cross product.
    c = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end

function y = clamp3(x, lo, hi)
% CLAMP3 Element-wise saturation of 3x1 vector x to [lo, hi].
    y = zeros(3, 1);
    for ax = 1:3
        val = x(ax);
        if val > hi
            y(ax) = hi;
        elseif val < lo
            y(ax) = lo;
        else
            y(ax) = val;
        end
    end
end

function qn = quat_normalize(q)
% QUAT_NORMALIZE Unit-normalizes a 4x1 scalar-first quaternion safely.
    nrm = sqrt(q(1)*q(1) + q(2)*q(2) + q(3)*q(3) + q(4)*q(4));
    if nrm > 1.0e-12
        qn = q / nrm;
    else
        qn = [1.0; 0.0; 0.0; 0.0];
    end
end

function qc = quat_conj(q)
% QUAT_CONJ Conjugate of a scalar-first unit quaternion q = [qs; qv].
    qc = [q(1); -q(2); -q(3); -q(4)];
end

function q = quat_mul(qa, qb)
% QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions.
    q = [qa(1)*qb(1) - qa(2)*qb(2) - qa(3)*qb(3) - qa(4)*qb(4); ...
         qa(1)*qb(2) + qa(2)*qb(1) + qa(3)*qb(4) - qa(4)*qb(3); ...
         qa(1)*qb(3) - qa(2)*qb(4) + qa(3)*qb(1) + qa(4)*qb(2); ...
         qa(1)*qb(4) + qa(2)*qb(3) - qa(3)*qb(2) + qa(4)*qb(1)];
end

function dq = rotvec_to_quat(dtheta)
% ROTVEC_TO_QUAT Exact exponential map exp(0.5*dtheta) -> unit quaternion.
    ang2 = dtheta(1)*dtheta(1) + dtheta(2)*dtheta(2) + dtheta(3)*dtheta(3);
    if ang2 > 1.0e-16
        ang      = sqrt(ang2);
        half_ang = 0.5 * ang;
        scale    = sin(half_ang) / ang;
        dq       = [cos(half_ang); scale * dtheta(1); scale * dtheta(2); scale * dtheta(3)];
    else
        scale = 0.5 - ang2 / 48.0;
        dq    = [1.0 - 0.125 * ang2; scale * dtheta(1); scale * dtheta(2); scale * dtheta(3)];
    end
end

function A = quat_to_dcm(q)
% QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion q.
    q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4);
    A = [q1*q1 + q2*q2 - q3*q3 - q4*q4, 2.0*(q2*q3 + q1*q4),           2.0*(q2*q4 - q1*q3); ...
         2.0*(q2*q3 - q1*q4),           q1*q1 - q2*q2 + q3*q3 - q4*q4, 2.0*(q3*q4 + q1*q2); ...
         2.0*(q2*q4 + q1*q3),           2.0*(q3*q4 - q1*q2),           q1*q1 - q2*q2 - q3*q3 + q4*q4];
end
