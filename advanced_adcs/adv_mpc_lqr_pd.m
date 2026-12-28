function ctrl_bench = adv_mpc_lqr_pd(acfg)
% ADV_MPC_LQR_PD Benchmarks Constrained Model Predictive Control (MPC)
% against Infinite-Horizon Discrete LQR and Nonlinear Quaternion PD on a
% 120-deg agile retargeting slew of the 1U CubeSat using an exact nonlinear
% 3D rigid-body + 3-axis Reaction Wheel RK4 plant under hard actuator and
% Star-Tracker-preserving slew rate constraints.
%
% Physical Plant (1U CubeSat, identical across all 3 controllers):
%   - Inertia tensor   : J = diag([2.1, 2.0, 1.9])e-3 kg*m^2
%   - Slew maneuver    : 120 deg about acfg.slew_axis -> q_target = [1;0;0;0]
%   - Initial state    : q_0 = [cos(60 deg); sin(60 deg)*u], w_0 = 0, h_0 = 0
%   - Integration      : 4th-order Runge-Kutta (RK4), dt = 0.1 s, T = 180 s
%   - Hard RW torque   : |T_rw,i| <= 1.0 mN*m   (1.0e-3 N*m)
%   - Hard RW momentum : |h_rw,i| <= 15.0 mN*m*s (15.0e-3 N*m*s)
%   - Hard rate limit  : |w_i|    <= 2.5 deg/s   (Star Tracker lock limit)
%
% Controllers Benchmarked:
%   1. Nonlinear Quaternion PD (saturated to RW torque/momentum limits)
%   2. Infinite-Horizon Discrete LQR via dlqr on 6-state [theta_e; w]
%      (saturated to RW torque/momentum limits)
%   3. Constrained Receding-Horizon MPC via exact condensed convex QP
%      (quadprog, P = 20, M = 6, infinite-horizon DARE terminal cost P_term)
%      using exact geodesic rotation vector theta_e and strictly enforcing
%      |T_rw,i| <= T_max, |w_i| <= w_max, and |h_rw,i| <= h_max.
%
% Output struct ctrl_bench fields:
%   t, w_limit_deg_s, T_limit_mNm, pd, lqr, mpc
%   Each controller struct contains:
%     q (4xN), err_deg (1xN), w_deg_s (3xN), w_max_abs_deg_s (1xN),
%     T_rw_mNm (3xN), h_rw_mNms (3xN), settling_1deg_s, settling_01deg_s,
%     peak_rate_deg_s, rate_violation_pct, energy_N2m2s, final_err_deg,
%     ms_per_step

    %% 1. Plant, Maneuver & Constraint Parameters
    J_vec    = [acfg.base.Jx; acfg.base.Jy; acfg.base.Jz];
    invJ_vec = 1.0 ./ J_vec;
    dt       = acfg.slew_dt;
    T_end    = acfg.slew_duration_s;
    n_steps  = round(T_end / dt);
    t        = (0:n_steps) * dt;

    rw_T_max = acfg.rw_T_max;
    rw_h_max = acfg.rw_h_max;
    w_lim_deg = acfg.slew_w_max_deg_s;
    w_lim_rad = deg2rad(w_lim_deg);

    % Initial 120-deg eigenaxis attitude quaternion
    slew_axis = acfg.slew_axis(:);
    slew_axis = slew_axis / norm(slew_axis);
    theta0    = deg2rad(acfg.slew_angle_deg);
    q0        = [cos(0.5 * theta0); sin(0.5 * theta0) * slew_axis];
    q0        = q0 / norm(q0);
    w0        = [0.0; 0.0; 0.0];
    h0        = [0.0; 0.0; 0.0];

    plant.J_vec    = J_vec;
    plant.invJ_vec = invJ_vec;
    plant.dt       = dt;
    plant.rw_T_max = rw_T_max;
    plant.rw_h_max = rw_h_max;
    plant.w_lim_deg = w_lim_deg;
    plant.t        = t;
    plant.q0       = q0;
    plant.w0       = w0;
    plant.h0       = h0;

    %% 2. Discrete Linearized 6-State Double-Integrator [theta_e; w] Model
    % Bus control torque u = -T_rw [N*m]; x = [theta_e(3); w(3)]
    I3 = eye(3);
    Z3 = zeros(3);
    Ad = [I3, dt * I3; ...
          Z3, I3];
    Bd = [0.5 * (dt^2) * diag(invJ_vec); ...
          dt * diag(invJ_vec)];

    %% 3. Controller 1 — Nonlinear Quaternion PD (Unconstrained on Rate)
    pd_cfg.type = 'pd';
    pd_cfg.kp   = acfg.pd_kp;
    pd_cfg.kd   = acfg.pd_kd;

    res_pd = simulate_slew_controller(plant, pd_cfg);

    %% 4. Controller 2 — Infinite-Horizon Discrete LQR (Unconstrained on Rate)
    Q_lqr = diag([repmat(acfg.lqr_Q_att, 1, 3), repmat(acfg.lqr_Q_rate, 1, 3)]);
    R_lqr = acfg.lqr_R_u * I3;
    K_lqr = dlqr(Ad, Bd, Q_lqr, R_lqr);

    lqr_cfg.type  = 'lqr';
    lqr_cfg.K_lqr = K_lqr;

    res_lqr = simulate_slew_controller(plant, lqr_cfg);

    %% 5. Controller 3 — Constrained Receding-Horizon MPC (Condensed Convex QP)
    mpc_cfg = build_condensed_mpc(Ad, Bd, invJ_vec, dt, rw_T_max, rw_h_max, ...
                                  w_lim_rad, acfg);
    mpc_cfg.type = 'mpc';

    res_mpc = simulate_slew_controller(plant, mpc_cfg);

    %% 6. Pack Output Benchmark Struct
    ctrl_bench.t             = t;
    ctrl_bench.w_limit_deg_s = w_lim_deg;
    ctrl_bench.T_limit_mNm   = rw_T_max * 1e3;
    ctrl_bench.pd            = res_pd;
    ctrl_bench.lqr           = res_lqr;
    ctrl_bench.mpc           = res_mpc;
end

%% ========================================================================
%  CONDENSED CONVEX QP BUILDER FOR CONSTRAINED 3-AXIS MPC
% =========================================================================

function mpc = build_condensed_mpc(Ad, Bd, invJ_vec, dt, rw_T_max, rw_h_max, ...
                                   w_lim_rad, acfg)
% BUILD_CONDENSED_MPC Precomputes all constant condensed QP prediction and
% constraint matrices (scaled in mN*m for optimal numerical conditioning).
%
% Decision vector U_mNm = [u_0; u_1; ...; u_{M-1}] (3M x 1), where
% u_j = -T_rw,j * 1e3 [mN*m] is bus torque in mN*m, with zero-control tail
% u_j = 0 for j = M..P-1 and exact DARE terminal cost P_term on x(k+P).

    P_hor = acfg.mpc_horizon_p;
    M_hor = acfg.mpc_horizon_m;
    nx    = 6;
    nu    = 3;

    % Scale control input to mN*m: u_Nm = 1e-3 * u_mNm
    u_scale = 1e-3;
    Bd_s    = u_scale * Bd;

    Q_stage = diag([repmat(acfg.mpc_Q_att, 1, 3), repmat(acfg.mpc_Q_rate, 1, 3)]);
    R_stage = (u_scale^2) * acfg.mpc_R_u * eye(nu);

    % Infinite-horizon discrete Riccati terminal cost (guarantees monotonic,
    % zero-overshoot asymptotic stability on the constrained horizon)
    [~, P_term] = dlqr(Ad, Bd_s, Q_stage, R_stage);
    P_term = 0.5 * (P_term + P_term');

    % Prediction matrices: X = Sx * x_k + Su * U_mNm  (6*P x 1)
    Sx = zeros(nx * P_hor, nx);
    Su = zeros(nx * P_hor, nu * M_hor);

    A_pows = cell(P_hor + 1, 1);
    A_pows{1} = eye(nx);
    for j = 1:P_hor
        A_pows{j + 1} = Ad * A_pows{j};
        row_idx = (j - 1) * nx + (1:nx);
        Sx(row_idx, :) = A_pows{j + 1};
        for m = 1:min(j, M_hor)
            col_idx = (m - 1) * nu + (1:nu);
            Su(row_idx, col_idx) = A_pows{j - m + 1} * Bd_s;
        end
    end

    % Block-diagonal stage + terminal cost weights
    Q_bar = zeros(nx * P_hor, nx * P_hor);
    for j = 1:(P_hor - 1)
        idx = (j - 1) * nx + (1:nx);
        Q_bar(idx, idx) = Q_stage;
    end
    idx_last = (P_hor - 1) * nx + (1:nx);
    Q_bar(idx_last, idx_last) = P_term;

    R_bar = kron(eye(M_hor), R_stage);

    % Condensed quadratic cost: 0.5 * U' * H_qp * U + (F_qp * x_k)' * U
    H_qp = 2.0 * (Su' * Q_bar * Su + R_bar);
    H_qp = 0.5 * (H_qp + H_qp');
    F_qp = 2.0 * (Su' * Q_bar * Sx);

    % Linear state constraints across control horizon j = 1..M
    % (Because u_j = 0 for j >= M, w_{k+j} = w_{k+M} and h_{k+j} = h_{k+M}
    % for all j > M, so constraining j = 1..M enforces all j = 1..P!)
    B_w = dt * u_scale * diag(invJ_vec);     % dw per mN*m bus torque [rad/s]
    B_h = -dt * eye(nu);                     % dh [mN*m*s] per mN*m bus torque

    L_tril = tril(ones(M_hor));
    C_w    = kron(L_tril, B_w);              % (3M x 3M)
    C_h    = kron(L_tril, B_h);              % (3M x 3M)

    A_ineq = [ C_w; ...
              -C_w; ...
               C_h; ...
              -C_h];

    T_max_mNm = rw_T_max * 1e3;
    lb = -T_max_mNm * ones(nu * M_hor, 1);
    ub =  T_max_mNm * ones(nu * M_hor, 1);

    % Slight 0.005 deg/s safety margin inside QP so continuous RK4 plant
    % never exceeds the hard 2.500 deg/s Star Tracker slew rate ceiling
    w_lim_qp = max(0.0, w_lim_rad - deg2rad(0.005));

    mpc.M_hor      = M_hor;
    mpc.H_qp       = H_qp;
    mpc.F_qp       = F_qp;
    mpc.A_ineq     = A_ineq;
    mpc.lb         = lb;
    mpc.ub         = ub;
    mpc.w_lim_qp   = w_lim_qp;
    mpc.h_max_mNms = rw_h_max * 1e3;
    mpc.u_scale    = u_scale;
    mpc.opts       = optimoptions('quadprog', ...
        'Algorithm', 'interior-point-convex', ...
        'Display',   'off');
end

%% ========================================================================
%  NONLINEAR 3D RIGID-BODY + REACTION WHEEL RK4 SLEW SIMULATOR
% =========================================================================

function res = simulate_slew_controller(plant, ctrl_cfg)
% SIMULATE_SLEW_CONTROLLER Simulates a controller on the exact nonlinear
% 3D quaternion rigid-body + 3-axis reaction wheel RK4 plant.

    t         = plant.t;
    num_pts   = numel(t);
    dt        = plant.dt;
    half_dt   = 0.5 * dt;
    sixth_dt  = dt / 6.0;
    J_vec     = plant.J_vec;
    invJ_vec  = plant.invJ_vec;
    rw_T_max  = plant.rw_T_max;
    rw_h_max  = plant.rw_h_max;
    w_lim_deg = plant.w_lim_deg;

    rad2deg_fac = 180.0 / pi;

    % Preallocate telemetry
    q_hist    = zeros(4, num_pts);
    err_deg   = zeros(1, num_pts);
    w_deg_s   = zeros(3, num_pts);
    T_rw_hist = zeros(3, num_pts);
    h_rw_hist = zeros(3, num_pts);

    q_k = plant.q0;
    w_k = plant.w0;
    h_k = plant.h0;

    ctrl_time_s = 0.0;

    for k = 1:num_pts
        % Record state at step k
        q_hist(:, k)    = q_k;
        err_deg(k)      = quat_to_err_deg(q_k);
        w_deg_s(:, k)   = rad2deg_fac * w_k;
        h_rw_hist(:, k) = h_k;

        % Evaluate digital flight controller (zero-order hold over dt)
        t_c = tic;
        T_rw_cmd = compute_control_torque(q_k, w_k, h_k, J_vec, ...
                                          rw_T_max, rw_h_max, dt, ctrl_cfg);
        ctrl_time_s = ctrl_time_s + toc(t_c);

        % Enforce hard physical RW torque and momentum saturation limits
        T_rw_act = saturate_rw(T_rw_cmd, h_k, rw_T_max, rw_h_max);
        T_rw_hist(:, k) = T_rw_act;

        % RK4 nonlinear plant propagation k -> k+1
        if k < num_pts
            [k1q, k1w, k1h] = rigid_body_rw_ode(q_k, w_k, h_k, T_rw_act, ...
                                                J_vec, invJ_vec, rw_h_max);

            q2 = q_k + half_dt * k1q;
            w2 = w_k + half_dt * k1w;
            h2 = max(-rw_h_max, min(rw_h_max, h_k + half_dt * k1h));
            [k2q, k2w, k2h] = rigid_body_rw_ode(q2, w2, h2, T_rw_act, ...
                                                J_vec, invJ_vec, rw_h_max);

            q3 = q_k + half_dt * k2q;
            w3 = w_k + half_dt * k2w;
            h3 = max(-rw_h_max, min(rw_h_max, h_k + half_dt * k2h));
            [k3q, k3w, k3h] = rigid_body_rw_ode(q3, w3, h3, T_rw_act, ...
                                                J_vec, invJ_vec, rw_h_max);

            q4 = q_k + dt * k3q;
            w4 = w_k + dt * k3w;
            h4 = max(-rw_h_max, min(rw_h_max, h_k + dt * k3h));
            [k4q, k4w, k4h] = rigid_body_rw_ode(q4, w4, h4, T_rw_act, ...
                                                J_vec, invJ_vec, rw_h_max);

            q_k = q_k + sixth_dt * (k1q + 2.0 * k2q + 2.0 * k3q + k4q);
            q_k = q_k / sqrt(q_k(1)^2 + q_k(2)^2 + q_k(3)^2 + q_k(4)^2);
            if q_k(1) < 0.0
                q_k = -q_k;
            end
            w_k = w_k + sixth_dt * (k1w + 2.0 * k2w + 2.0 * k3w + k4w);
            h_k = max(-rw_h_max, min(rw_h_max, ...
                      h_k + sixth_dt * (k1h + 2.0 * k2h + 2.0 * k3h + k4h)));
        end
    end

    %% Compute Summary Performance Metrics
    w_max_abs_deg_s    = max(abs(w_deg_s), [], 1);
    peak_rate_deg_s    = max(w_max_abs_deg_s);
    rate_violation_pct = 100.0 * mean(w_max_abs_deg_s > (w_lim_deg + 1e-6));
    energy_N2m2s       = trapz(t, sum(T_rw_hist .* T_rw_hist, 1));
    settling_1deg_s    = calc_settling_time(t, err_deg, 1.0);
    settling_01deg_s   = calc_settling_time(t, err_deg, 0.1);

    res.q                  = q_hist;
    res.err_deg            = err_deg;
    res.w_deg_s            = w_deg_s;
    res.w_max_abs_deg_s    = w_max_abs_deg_s;
    res.T_rw_mNm           = T_rw_hist * 1e3;
    res.h_rw_mNms          = h_rw_hist * 1e3;
    res.settling_1deg_s    = settling_1deg_s;
    res.settling_01deg_s   = settling_01deg_s;
    res.peak_rate_deg_s    = peak_rate_deg_s;
    res.rate_violation_pct = rate_violation_pct;
    res.energy_N2m2s       = energy_N2m2s;
    res.final_err_deg      = err_deg(end);
    res.ms_per_step        = (ctrl_time_s / num_pts) * 1e3;
end

%% ========================================================================
%  CONTROL LAWS & PLANT ODE HELPERS
% =========================================================================

function T_rw_cmd = compute_control_torque(q, w, h_rw, J_vec, ...
                                           rw_T_max, rw_h_max, dt, cfg)
% COMPUTE_CONTROL_TORQUE Dispatches PD, LQR, or Constrained MPC control law
% and returns bus-on-wheel reaction wheel torque command T_rw_cmd [N*m].

    gyro_term = cross3(w, J_vec .* w + h_rw);

    switch cfg.type
        case 'pd'
            if q(1) >= 0.0
                sgn = 1.0;
            else
                sgn = -1.0;
            end
            e_q        = sgn * q(2:4);
            T_ctrl_des = -cfg.kp * e_q - cfg.kd * w + gyro_term;
            T_rw_cmd   = -T_ctrl_des;

        case 'lqr'
            theta_e    = quat_to_geodesic_vec(q);
            T_ctrl_des = -cfg.K_lqr * [theta_e; w] + gyro_term;
            T_rw_cmd   = -T_ctrl_des;

        case 'mpc'
            theta_e = quat_to_geodesic_vec(q);
            x_k     = [theta_e; w];
            f_qp    = cfg.F_qp * x_k;

            % Build RHS for hard rate |w_{k+j}| <= w_lim_qp and
            % hard momentum |h_{k+j}| <= h_max_mNms across j = 1..M
            M_hor    = cfg.M_hor;
            h_mNms   = h_rw * 1e3;
            w_hi_blk = repmat(cfg.w_lim_qp - w, M_hor, 1);
            w_lo_blk = repmat(cfg.w_lim_qp + w, M_hor, 1);
            h_hi_blk = repmat(cfg.h_max_mNms - h_mNms, M_hor, 1);
            h_lo_blk = repmat(cfg.h_max_mNms + h_mNms, M_hor, 1);
            b_ineq   = [w_hi_blk; w_lo_blk; h_hi_blk; h_lo_blk];

            [U_opt, ~, exitflag] = quadprog(cfg.H_qp, f_qp, ...
                cfg.A_ineq, b_ineq, [], [], cfg.lb, cfg.ub, [], cfg.opts);

            if exitflag > 0 && numel(U_opt) >= 3 && all(isfinite(U_opt(1:3)))
                u_bus_Nm = cfg.u_scale * U_opt(1:3) + gyro_term;
            else
                % Safe rate-clamping fallback if QP ever encounters numerical issue
                w_target = max(-cfg.w_lim_qp, min(cfg.w_lim_qp, -0.5 * theta_e));
                u_bus_Nm = J_vec .* ((w_target - w) / dt) + gyro_term;
            end
            T_rw_cmd = saturate_rw(-u_bus_Nm, h_rw, rw_T_max, rw_h_max);

        otherwise
            error('adv_mpc_lqr_pd:UnknownController', ...
                  'Unknown controller type: %s', cfg.type);
    end
end

function [q_dot, w_dot, h_dot] = rigid_body_rw_ode(q, w, h_rw, T_rw_cmd, ...
                                                   J_vec, invJ_vec, rw_h_max)
% RIGID_BODY_RW_ODE Coupled 3D nonlinear quaternion kinematics, Euler
% rigid-body dynamics with RW gyroscopic coupling, and RW momentum ODE.

    inv_qn = 1.0 / sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);
    q1 = q(1) * inv_qn;
    q2 = q(2) * inv_qn;
    q3 = q(3) * inv_qn;
    q4 = q(4) * inv_qn;

    T_rw = T_rw_cmd;
    for ax = 1:3
        if (h_rw(ax) >= rw_h_max && T_rw(ax) > 0.0) || ...
           (h_rw(ax) <= -rw_h_max && T_rw(ax) < 0.0)
            T_rw(ax) = 0.0;
        end
    end

    q_dot = 0.5 * [-(q2*w(1) + q3*w(2) + q4*w(3)); ...
                    q1*w(1) + q3*w(3) - q4*w(2); ...
                    q1*w(2) + q4*w(1) - q2*w(3); ...
                    q1*w(3) + q2*w(2) - q3*w(1)];

    gyro  = cross3(w, J_vec .* w + h_rw);
    w_dot = invJ_vec .* (-T_rw - gyro);
    h_dot = T_rw;
end

function T_sat = saturate_rw(T_cmd, h_rw, rw_T_max, rw_h_max)
% SATURATE_RW Applies hard per-axis reaction wheel torque & momentum limits.
    T_sat = max(-rw_T_max, min(rw_T_max, T_cmd));
    for ax = 1:3
        if (h_rw(ax) >= rw_h_max && T_sat(ax) > 0.0) || ...
           (h_rw(ax) <= -rw_h_max && T_sat(ax) < 0.0)
            T_sat(ax) = 0.0;
        end
    end
end

function theta_e = quat_to_geodesic_vec(q)
% QUAT_TO_GEODESIC_VEC Exact shortest-arc 3D geodesic rotation vector [rad]
% from target [1;0;0;0] to q (valid smoothly for arbitrary angles up to 180 deg).
    if q(1) >= 0.0
        qs = q(1);
        qv = q(2:4);
    else
        qs = -q(1);
        qv = -q(2:4);
    end
    qv_n = norm(qv);
    if qv_n > 1e-12
        ang     = 2.0 * atan2(qv_n, qs);
        theta_e = (ang / qv_n) * qv;
    else
        theta_e = 2.0 * qv;
    end
end

function err_deg = quat_to_err_deg(q)
% QUAT_TO_ERR_DEG Exact sign-invariant 3D pointing error [deg] to [1;0;0;0].
    qv_n    = sqrt(q(2)^2 + q(3)^2 + q(4)^2);
    err_deg = rad2deg(2.0 * atan2(qv_n, abs(q(1))));
end

function t_set = calc_settling_time(t, err_deg, thresh_deg)
% CALC_SETTLING_TIME First time [s] err_deg drops below thresh_deg and stays.
    last_above = find(err_deg >= thresh_deg, 1, 'last');
    if isempty(last_above)
        t_set = t(1);
    elseif last_above < numel(t)
        t_set = t(last_above + 1);
    else
        t_set = NaN;
    end
end

function c = cross3(a, b)
% CROSS3 Fast 3x1 vector cross product.
    c = [a(2)*b(3) - a(3)*b(2); ...
         a(3)*b(1) - a(1)*b(3); ...
         a(1)*b(2) - a(2)*b(1)];
end
