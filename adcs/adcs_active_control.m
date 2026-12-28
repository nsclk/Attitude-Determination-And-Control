function ctrl = adcs_active_control(cfg, p4, env)
% ADCS_ACTIVE_CONTROL Two-phase closed-loop 3-axis active ADCS simulation
% for a 1U LEO CubeSat using RK4 integration (dt = 0.1 s, t = 0..5400 s).
%
% Mission Phases:
%   Phase A (t < cfg.ctrl_t_switch = 2200 s):
%     Pure magnetorquer B-dot detumbling (T_rw = 0) from post-deployment
%     tumbling rate w_bi(0) = [0.08; -0.06; 0.05] rad/s (~6.41 deg/s).
%     Uses the critically-damped rotating-dipole B-dot gain bound
%     k_bdot = min(cfg.bdot_gain, 3 * w0 * J_min) (Avanzini & Giulietti) to
%     avoid adiabatic magnetic-field tracking (Zeno locking) in the polar
%     LEO dipole field while ensuring strict energy dissipation:
%       m_cmd = +(k_bdot / |B_b|^2) * (w_bi x B_b)
%       T_mtq = m_sat x B_b  =>  w_bi' * T_mtq <= 0  (even under saturation).
%
%   Phase B (t >= cfg.ctrl_t_switch = 2200 s):
%     3-axis nadir-pointing quaternion PD control with gyroscopic decoupling
%     using 3 orthogonal reaction wheels, coupled with continuous
%     magnetorquer momentum dumping:
%       T_ctrl_des = -kp * e_q - kd * w_bo + w_bi x (J*w_bi + h_rw)
%       T_rw_cmd   = -T_ctrl_des  (bus-on-wheel; reaction torque is -T_rw)
%       m_dump     = +(dump_gain / |B_b|^2) * (h_rw x B_b)
%     Momentum-dumping sign verification:
%       T_mtq = m_dump x B_b = (dump_gain / |B_b|^2) * ((h_rw x B_b) x B_b)
%             = -dump_gain * h_rw_perp.
%       At steady-state nadir pointing (w_dot = 0, T_dist ~ 0),
%       T_mtq - T_rw = 0 => h_rw_dot = T_rw = T_mtq = -dump_gain * h_rw_perp,
%       so d/dt(0.5 * ||h_rw||^2) = h_rw' * T_mtq = -dump_gain * ||h_rw_perp||^2 <= 0.
%
% Conventions (matching Problem 1-5):
%   - Scalar-first unit quaternion q = [q1; q2; q3; q4] = [qs; qv].
%   - Passive Orbit->Body DCM:
%       A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv).
%   - Exact 3D LVLH Orbit->Body kinematics:
%       w_bo  = w_bi + w0 * A(:, 2)
%       q_dot = 0.5 * [-qv'*w_bo; qs*w_bo + cross(qv, w_bo)].
%   - Coupled rigid-body + 3-axis reaction wheel dynamics:
%       J * w_bi_dot + w_bi x (J*w_bi + h_rw) = T_mtq + T_dist - T_rw
%       h_rw_dot = T_rw.
%   - Live environmental disturbance torques (gravity-gradient, aerodynamic
%     drag, solar radiation pressure with eclipse gating, and residual
%     magnetic dipole) evaluated continuously at the live attitude A(q).

    %% 1. Extract Parameters & Precompute Physical Constants
    p       = cfg.base;
    t       = p.t;
    dt      = p.dt;
    num_pts = numel(t);

    J_vec    = [p.Jx; p.Jy; p.Jz];
    invJ_vec = 1.0 ./ J_vec;
    J_min    = min(J_vec);

    r0    = p.r0;
    w0    = p.w0;
    v_orb = w0 * r0;

    % Environmental disturbance torque constants (matching adcs_space_environment)
    phys.J_vec      = J_vec;
    phys.invJ_vec   = invJ_vec;
    phys.w0         = w0;
    phys.gg_coeff   = 3.0 * p.mu / (r0^3);
    phys.aero_force = 0.5 * cfg.rho_atm * (v_orb^2) * cfg.C_D * cfg.sat_area;
    phys.srp_force  = cfg.P_sun * (1.0 + cfg.q_refl) * cfg.sat_area;
    phys.r_cp       = cfg.r_cp;
    phys.m_residual = cfg.m_residual;

    % Controller parameters & actuator limits
    % Critically-damped rotating-dipole B-dot gain cap: in a polar LEO dipole
    % field (average inertial field rotation rate Omega_B ~ 1.5*w0), the
    % rotating-frame eigenproblem lambda^2 + (k/J)*lambda + Omega_B^2 = 0
    % achieves maximum decay rate at k_opt = 2*Omega_B*J_min = 3*w0*J_min.
    % Gains far above k_opt lock w_bi parallel to B(t) (adiabatic tracking).
    k_bdot_opt = 3.0 * w0 * J_min;
    k_bdot_eff = min(cfg.bdot_gain, k_bdot_opt);

    phys.k_bdot    = k_bdot_eff;
    phys.mtq_m_max = cfg.mtq_m_max;
    phys.dump_gain = cfg.dump_gain;
    phys.rw_T_max  = cfg.rw_T_max;
    phys.rw_h_max  = cfg.rw_h_max;
    phys.pd_kp     = cfg.pd_kp;
    phys.pd_kd     = cfg.pd_kd;

    t_switch = cfg.ctrl_t_switch;

    % Orbit-frame environmental fields
    H_orb       = p4.H;             % 3 x num_pts [T]
    sun_orb     = env.sun_orb;      % 3 x num_pts [-]
    in_sunlight = env.in_sunlight;  % 1 x num_pts [logical]

    %% 2. Preallocate Telemetry Arrays
    phase            = ones(1, num_pts);
    q_hist           = zeros(4, num_pts);
    euler_deg        = zeros(3, num_pts);
    mrp_hist         = zeros(3, num_pts);
    w_bi_hist        = zeros(3, num_pts);
    w_bo_hist        = zeros(3, num_pts);
    w_norm_deg_s     = zeros(1, num_pts);
    pointing_err_deg = zeros(1, num_pts);
    m_mtq_hist       = zeros(3, num_pts);
    T_mtq_hist       = zeros(3, num_pts);
    T_rw_hist        = zeros(3, num_pts);
    h_rw_hist        = zeros(3, num_pts);
    T_dist_hist      = zeros(3, num_pts);

    %% 3. Initial State (Post-Rocket Separation Tumbling)
    eul0_rad = deg2rad(cfg.ctrl_euler0_deg);
    q_k = euler_zyx_to_quat(eul0_rad(1), eul0_rad(2), eul0_rad(3));
    q_k = q_k / norm(q_k);
    w_k = cfg.ctrl_w0_tumble(:);
    h_k = [0.0; 0.0; 0.0];

    rad2deg_fac = 180.0 / pi;
    half_dt     = 0.5 * dt;
    sixth_dt    = dt / 6.0;
    rw_h_max    = cfg.rw_h_max;

    %% 4. RK4 Closed-Loop Integration Loop
    for k = 1:(num_pts - 1)
        is_phase1 = (t(k) < t_switch - 1e-9);

        H_k    = H_orb(:, k);
        s_k    = sun_orb(:, k);
        sun_k  = in_sunlight(k);

        H_next   = H_orb(:, k + 1);
        s_next   = sun_orb(:, k + 1);
        sun_next = in_sunlight(k + 1);
        H_mid    = 0.5 * (H_k + H_next);
        s_mid    = 0.5 * (s_k + s_next);

        % Stage 1 (also provides exact step-k telemetry)
        [k1q, k1w, k1h, A_k, w_bo_k, m_k, T_mtq_k, T_rw_k, T_dist_k] = ...
            eval_dynamics(is_phase1, q_k, w_k, h_k, H_k, s_k, sun_k, phys);

        % Record telemetry at index k
        if is_phase1
            phase(k) = 1;
        else
            phase(k) = 2;
        end
        q_hist(:, k)       = q_k;
        euler_deg(:, k)    = rad2deg_fac * dcm_to_euler_zyx(A_k);
        if q_k(1) >= 0.0
            sgn_k = 1.0;
        else
            sgn_k = -1.0;
        end
        mrp_hist(:, k)     = (sgn_k * q_k(2:4)) / (1.0 + abs(q_k(1)));
        w_bi_hist(:, k)    = w_k;
        w_bo_hist(:, k)    = w_bo_k;
        w_norm_deg_s(k)    = rad2deg_fac * sqrt(w_k(1)^2 + w_k(2)^2 + w_k(3)^2);
        qv_norm            = sqrt(q_k(2)^2 + q_k(3)^2 + q_k(4)^2);
        pointing_err_deg(k) = rad2deg_fac * 2.0 * atan2(qv_norm, abs(q_k(1)));
        m_mtq_hist(:, k)   = m_k;
        T_mtq_hist(:, k)   = T_mtq_k;
        T_rw_hist(:, k)    = T_rw_k;
        h_rw_hist(:, k)    = h_k;
        T_dist_hist(:, k)  = T_dist_k;

        % Stage 2 (midpoint)
        q2 = q_k + half_dt * k1q;
        w2 = w_k + half_dt * k1w;
        h2 = max(-rw_h_max, min(rw_h_max, h_k + half_dt * k1h));
        [k2q, k2w, k2h] = eval_dynamics(is_phase1, q2, w2, h2, H_mid, s_mid, sun_k, phys);

        % Stage 3 (midpoint)
        q3 = q_k + half_dt * k2q;
        w3 = w_k + half_dt * k2w;
        h3 = max(-rw_h_max, min(rw_h_max, h_k + half_dt * k2h));
        [k3q, k3w, k3h] = eval_dynamics(is_phase1, q3, w3, h3, H_mid, s_mid, sun_k, phys);

        % Stage 4 (endpoint)
        q4 = q_k + dt * k3q;
        w4 = w_k + dt * k3w;
        h4 = max(-rw_h_max, min(rw_h_max, h_k + dt * k3h));
        [k4q, k4w, k4h] = eval_dynamics(is_phase1, q4, w4, h4, H_next, s_next, sun_next, phys);

        % RK4 state update + quaternion renormalization + RW momentum clamp
        q_k = q_k + sixth_dt * (k1q + 2.0 * k2q + 2.0 * k3q + k4q);
        q_k = q_k / sqrt(q_k(1)^2 + q_k(2)^2 + q_k(3)^2 + q_k(4)^2);
        w_k = w_k + sixth_dt * (k1w + 2.0 * k2w + 2.0 * k3w + k4w);
        h_k = max(-rw_h_max, min(rw_h_max, h_k + sixth_dt * (k1h + 2.0 * k2h + 2.0 * k3h + k4h)));
    end

    %% 5. Final Sample Telemetry (k = num_pts)
    is_phase1 = (t(num_pts) < t_switch - 1e-9);
    [~, ~, ~, A_end, w_bo_end, m_end, T_mtq_end, T_rw_end, T_dist_end] = ...
        eval_dynamics(is_phase1, q_k, w_k, h_k, H_orb(:, num_pts), ...
                      sun_orb(:, num_pts), in_sunlight(num_pts), phys);

    if is_phase1
        phase(num_pts) = 1;
    else
        phase(num_pts) = 2;
    end
    q_hist(:, num_pts)        = q_k;
    euler_deg(:, num_pts)     = rad2deg_fac * dcm_to_euler_zyx(A_end);
    if q_k(1) >= 0.0
        sgn_end = 1.0;
    else
        sgn_end = -1.0;
    end
    mrp_hist(:, num_pts)      = (sgn_end * q_k(2:4)) / (1.0 + abs(q_k(1)));
    w_bi_hist(:, num_pts)     = w_k;
    w_bo_hist(:, num_pts)     = w_bo_end;
    w_norm_deg_s(num_pts)     = rad2deg_fac * sqrt(w_k(1)^2 + w_k(2)^2 + w_k(3)^2);
    qv_norm_end               = sqrt(q_k(2)^2 + q_k(3)^2 + q_k(4)^2);
    pointing_err_deg(num_pts) = rad2deg_fac * 2.0 * atan2(qv_norm_end, abs(q_k(1)));
    m_mtq_hist(:, num_pts)    = m_end;
    T_mtq_hist(:, num_pts)    = T_mtq_end;
    T_rw_hist(:, num_pts)     = T_rw_end;
    h_rw_hist(:, num_pts)     = h_k;
    T_dist_hist(:, num_pts)   = T_dist_end;

    %% 6. Summary Performance Metrics
    idx_phase2 = find(t >= t_switch - 1e-9);
    if ~isempty(idx_phase2)
        idx_sw = idx_phase2(1);
        detumble_final_rate_deg_s = w_norm_deg_s(idx_sw);

        err_p2     = pointing_err_deg(idx_phase2);
        t_p2       = t(idx_phase2);
        last_above = find(err_p2 >= 1.0, 1, 'last');
        if isempty(last_above)
            nadir_settling_time_s = 0.0;
        elseif last_above < numel(idx_phase2)
            nadir_settling_time_s = t_p2(last_above + 1) - t_switch;
        else
            nadir_settling_time_s = NaN;
        end
    else
        detumble_final_rate_deg_s = w_norm_deg_s(num_pts);
        nadir_settling_time_s     = NaN;
    end

    ss_mask = (t >= 3000.0 - 1e-9);
    if any(ss_mask)
        nadir_ss_err_deg = sqrt(mean(pointing_err_deg(ss_mask).^2));
    else
        nadir_ss_err_deg = NaN;
    end

    max_h_rw_mNms = max(abs(h_rw_hist(:))) * 1e3;
    max_m_mtq_Am2 = max(abs(m_mtq_hist(:)));

    %% 7. Pack Output Struct
    ctrl.t                         = t;
    ctrl.phase                     = phase;
    ctrl.q                         = q_hist;
    ctrl.euler_deg                 = euler_deg;
    ctrl.mrp                       = mrp_hist;
    ctrl.w_bi                      = w_bi_hist;
    ctrl.w_bo                      = w_bo_hist;
    ctrl.w_norm_deg_s              = w_norm_deg_s;
    ctrl.pointing_err_deg          = pointing_err_deg;
    ctrl.m_mtq                     = m_mtq_hist;
    ctrl.T_mtq                     = T_mtq_hist;
    ctrl.T_rw                      = T_rw_hist;
    ctrl.h_rw                      = h_rw_hist;
    ctrl.T_dist                    = T_dist_hist;
    ctrl.detumble_final_rate_deg_s = detumble_final_rate_deg_s;
    ctrl.nadir_settling_time_s     = nadir_settling_time_s;
    ctrl.nadir_ss_err_deg          = nadir_ss_err_deg;
    ctrl.max_h_rw_mNms             = max_h_rw_mNms;
    ctrl.max_m_mtq_Am2             = max_m_mtq_Am2;
    ctrl.bdot_gain_eff             = k_bdot_eff;
end

%% ========================================================================
%  LOCAL HELPER FUNCTIONS
% =========================================================================

function [q_dot, w_dot, h_dot, A, w_bo, m_sat, T_mtq, T_rw, T_dist] = ...
        eval_dynamics(is_phase1, q, w_bi, h_rw, H_orb, sun_orb, sunlit, phys)
% EVAL_DYNAMICS Evaluates live environmental disturbances, active control
% laws, and coupled rigid-body + reaction wheel + quaternion ODEs.

    % Unit-normalize quaternion for exact DCM orthogonality inside RK4 stages
    inv_qn = 1.0 / sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);
    q1 = q(1) * inv_qn;
    q2 = q(2) * inv_qn;
    q3 = q(3) * inv_qn;
    q4 = q(4) * inv_qn;

    % Passive Orbit->Body DCM A(q) = (qs^2 - qv'*qv)*I + 2*qv*qv' - 2*qs*skew(qv)
    a11 = q1*q1 + q2*q2 - q3*q3 - q4*q4;
    a12 = 2.0 * (q2*q3 + q1*q4);
    a13 = 2.0 * (q2*q4 - q1*q3);

    a21 = 2.0 * (q2*q3 - q1*q4);
    a22 = q1*q1 - q2*q2 + q3*q3 - q4*q4;
    a23 = 2.0 * (q3*q4 + q1*q2);

    a31 = 2.0 * (q2*q4 + q1*q3);
    a32 = 2.0 * (q3*q4 - q1*q2);
    a33 = q1*q1 - q2*q2 - q3*q3 + q4*q4;

    A = [a11, a12, a13; ...
         a21, a22, a23; ...
         a31, a32, a33];

    % Exact 3D LVLH body-to-orbit angular velocity: w_bo = w_bi + w0 * A(:, 2)
    w_bo = [w_bi(1) + phys.w0 * a12; ...
            w_bi(2) + phys.w0 * a22; ...
            w_bi(3) + phys.w0 * a32];

    % Body-frame magnetic field [T]
    B_b = [a11*H_orb(1) + a12*H_orb(2) + a13*H_orb(3); ...
           a21*H_orb(1) + a22*H_orb(2) + a23*H_orb(3); ...
           a31*H_orb(1) + a32*H_orb(2) + a33*H_orb(3)];
    B2 = max(B_b(1)^2 + B_b(2)^2 + B_b(3)^2, 1e-12);

    % Live environmental disturbance torques at current attitude A(q)
    J_vec = phys.J_vec;
    n_b   = [a13; a23; a33];                      % Nadir unit vector in body frame
    T_gg  = phys.gg_coeff * cross3(n_b, J_vec .* n_b);

    v_b    = [a11; a21; a31];                     % Along-track velocity unit vector
    T_aero = cross3(phys.r_cp, -phys.aero_force * v_b);

    if sunlit
        s_b   = [a11*sun_orb(1) + a12*sun_orb(2) + a13*sun_orb(3); ...
                 a21*sun_orb(1) + a22*sun_orb(2) + a23*sun_orb(3); ...
                 a31*sun_orb(1) + a32*sun_orb(2) + a33*sun_orb(3)];
        T_srp = cross3(phys.r_cp, -phys.srp_force * s_b);
    else
        T_srp = [0.0; 0.0; 0.0];
    end

    T_res  = cross3(phys.m_residual, B_b);
    T_dist = T_gg + T_aero + T_srp + T_res;

    % Gyroscopic coupling: w_bi x (J*w_bi + h_rw)
    H_tot     = J_vec .* w_bi + h_rw;
    gyro_term = cross3(w_bi, H_tot);

    % Active control law selection
    m_max = phys.mtq_m_max;
    if is_phase1
        % Phase A: B-dot magnetorquer detumbling only (T_rw = 0)
        % m_cmd = +(k_bdot / |B_b|^2) * (w_bi x B_b) => T_mtq = -k_bdot * w_bi_perp
        m_cmd = (phys.k_bdot / B2) * cross3(w_bi, B_b);
        m_sat = max(-m_max, min(m_max, m_cmd));
        T_mtq = cross3(m_sat, B_b);
        T_rw  = [0.0; 0.0; 0.0];
    else
        % Phase B: 3-axis nadir quaternion PD (RWs) + MTQ momentum dumping
        if q1 >= 0.0
            sgn = 1.0;
        else
            sgn = -1.0;
        end
        e_q = sgn * [q2; q3; q4];

        % Continuous magnetorquer momentum dumping:
        % m_dump = +(dump_gain / |B_b|^2) * (h_rw x B_b)
        % => T_mtq = m_dump x B_b = -dump_gain * h_rw_perp (dissipates ||h_rw||^2)
        m_cmd = (phys.dump_gain / B2) * cross3(h_rw, B_b);
        m_sat = max(-m_max, min(m_max, m_cmd));
        T_mtq = cross3(m_sat, B_b);

        % Desired spacecraft control torque + bus-on-wheel command T_rw = -T_ctrl_des
        T_ctrl_des = -phys.pd_kp * e_q - phys.pd_kd * w_bo + gyro_term;
        T_rw = max(-phys.rw_T_max, min(phys.rw_T_max, -T_ctrl_des));

        % Enforce per-axis reaction wheel momentum saturation
        h_max = phys.rw_h_max;
        for ax = 1:3
            if (h_rw(ax) >= h_max && T_rw(ax) > 0.0) || ...
               (h_rw(ax) <= -h_max && T_rw(ax) < 0.0)
                T_rw(ax) = 0.0;
            end
        end
    end

    % Exact quaternion kinematics: q_dot = 0.5 * [-qv'*w_bo; qs*w_bo + qv x w_bo]
    q_dot = 0.5 * [ -(q2*w_bo(1) + q3*w_bo(2) + q4*w_bo(3)); ...
                     q1*w_bo(1) + q3*w_bo(3) - q4*w_bo(2); ...
                     q1*w_bo(2) + q4*w_bo(1) - q2*w_bo(3); ...
                     q1*w_bo(3) + q2*w_bo(2) - q3*w_bo(1) ];

    % Coupled rigid-body + reaction wheel rotational dynamics
    w_dot = phys.invJ_vec .* (T_mtq + T_dist - T_rw - gyro_term);
    h_dot = T_rw;
end

function c = cross3(a, b)
% CROSS3 Fast 3x1 cross product without built-in validation overhead.
    c = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end

function q = euler_zyx_to_quat(phi, theta, psi)
% EULER_ZYX_TO_QUAT Converts 3-2-1 (ZYX) Euler angles [rad] to scalar-first
% unit quaternion q = [q1; q2; q3; q4] matching Problem 2 conventions.
    c1 = cos(0.5 * phi);   s1 = sin(0.5 * phi);
    c2 = cos(0.5 * theta); s2 = sin(0.5 * theta);
    c3 = cos(0.5 * psi);   s3 = sin(0.5 * psi);

    q = [ c1*c2*c3 + s1*s2*s3; ...
          s1*c2*c3 - c1*s2*s3; ...
          c1*s2*c3 + s1*c2*s3; ...
          c1*c2*s3 - s1*s2*c3 ];
end

function eul = dcm_to_euler_zyx(A)
% DCM_TO_EULER_ZYX Extracts 3-2-1 (ZYX) Euler angles [phi; theta; psi] [rad]
% from passive Orbit->Body DCM A = Rx(phi)*Ry(theta)*Rz(psi) matching Problem 1.
    s_th = max(-1.0, min(1.0, -A(1, 3)));
    theta = asin(s_th);
    if abs(A(1, 3)) < 1.0 - 1e-12
        phi = atan2(A(2, 3), A(3, 3));
        psi = atan2(A(1, 2), A(1, 1));
    else
        psi = 0.0;
        if A(1, 3) < 0.0
            phi = atan2(A(2, 1), A(2, 2));
        else
            phi = atan2(-A(2, 1), A(2, 2));
        end
    end
    eul = [phi; theta; psi];
end
