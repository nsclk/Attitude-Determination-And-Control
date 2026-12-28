function mekf = adcs_mekf_estimator(cfg, p1, p2, p4, p5, env)
% ADCS_MEKF_ESTIMATOR 9-state Multiplicative Extended Kalman Filter (MEKF)
% for full-orbit LEO CubeSat attitude determination with online MEMS
% gyroscope bias and 3-axis magnetometer bias calibration.
%
% Error-state vector (9x1):
%   dx = [dtheta(3); d_bg(3); d_bm(3)]
%   - dtheta : body-frame multiplicative attitude error [rad],
%              q_true = q_hat (x) [1; 0.5*dtheta], A_true = (I - skew(dtheta))*A_hat
%   - d_bg   : MEMS gyroscope bias error (bg_true - bg_hat) [rad/s]
%   - d_bm   : magnetometer bias error (bm_true - bm_hat) [uT]
%
% Conventions (matched to Problem 1-5):
%   - Scalar-first unit quaternion q = [q1; q2; q3; q4] = [qs; qv]
%   - Passive Orbit->Body DCM:
%       A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
%   - Body-to-orbit rate matching Problem 1:
%       w_bo = w_bi + [0; wo*cos(phi); -wo*sin(phi)], phi = atan2(A(2,3), A(3,3))
%
% Inputs:
%   cfg - ADCS configuration struct from adcs_config
%   p1  - Problem 1 attitude dynamics struct
%   p2  - Problem 2 unit quaternion truth struct
%   p4  - Problem 4 magnetic field model struct
%   p5  - Problem 5 magnetometer measurement struct
%   env - Space environment & multi-sensor struct from adcs_space_environment
%
% Output struct mekf fields:
%   t, q_hat (4xN), euler_hat (3xN, [phi;theta;psi] rad), bg_hat (3xN),
%   bm_hat (3xN), err_att_deg (1xN), err_euler_deg (3xN),
%   sigma_att_deg (3xN), sigma_bg (3xN), sigma_bm (3xN),
%   rms_att_sun_deg, rms_att_ecl_deg, rms_att_ss_deg,
%   final_bm_hat (3x1), final_bm_err_uT (3x1), final_bg_err (3x1)

    t          = p1.t;
    num_pts    = numel(t);
    dt         = cfg.base.dt;
    wo         = cfg.base.w_orbit;
    sun_stride = cfg.mekf_sun_stride;

    q_true     = p2.q;
    euler_true = [p1.phi; p1.theta; p1.psi];
    H_uT_all   = p4.H * cfg.base.T_to_uT;
    Bm_p       = p5.Bm_p;
    w_gyro     = env.w_gyro_meas;
    sun_orb    = env.sun_orb;
    sun_meas   = env.sun_body_meas;
    in_sun     = env.in_sunlight;
    in_ecl     = env.in_eclipse;

    %% Constant Matrices & Discrete Process Noise Q_d
    I3  = eye(3);
    I9  = eye(9);
    R_m = (cfg.base.sigma_m^2) * I3;
    R_s = (cfg.sun_sigma_rad^2) * I3;

    q_g  = cfg.mekf_q_gyro;
    q_bg = cfg.mekf_q_bg;
    q_bm = cfg.mekf_q_bm;

    Q_d = zeros(9, 9);
    Q_d(1:3, 1:3) = (q_g * dt + (1.0 / 3.0) * q_bg * (dt^3)) * I3;
    Q_d(1:3, 4:6) = (-0.5 * q_bg * (dt^2)) * I3;
    Q_d(4:6, 1:3) = Q_d(1:3, 4:6);
    Q_d(4:6, 4:6) = (q_bg * dt) * I3;
    Q_d(7:9, 7:9) = (q_bm * dt) * I3;

    A_c = zeros(9, 9);
    A_c(1:3, 4:6) = -I3;

    H_m = zeros(3, 9);
    H_m(:, 7:9) = I3;

    H_s = zeros(3, 9);

    %% Preallocate Output Arrays
    q_hat         = zeros(4, num_pts);
    euler_hat     = zeros(3, num_pts);
    bg_hat        = zeros(3, num_pts);
    bm_hat        = zeros(3, num_pts);
    err_att_deg   = zeros(1, num_pts);
    err_euler_deg = zeros(3, num_pts);
    sigma_att_deg = zeros(3, num_pts);
    sigma_bg      = zeros(3, num_pts);
    sigma_bm      = zeros(3, num_pts);

    %% Initialize State & Covariance at k = 1
    q_err0 = euler321_to_quat(deg2rad(cfg.mekf_init_err_deg));
    q_cur  = quat_mul(q_true(:, 1), q_err0);
    q_cur  = q_cur / norm(q_cur);
    if dot(q_cur, q_true(:, 1)) < 0
        q_cur = -q_cur;
    end

    bg_cur = zeros(3, 1);
    bm_cur = zeros(3, 1);

    P = diag([ ...
        repmat(deg2rad(cfg.mekf_P0_att_deg)^2, 1, 3), ...
        repmat(cfg.mekf_P0_bg^2, 1, 3), ...
        repmat(cfg.mekf_P0_bm^2, 1, 3)]);

    A_hat = quat_to_dcm(q_cur);
    eul_1 = dcm_to_euler321(A_hat);

    q_hat(:, 1)     = q_cur;
    euler_hat(:, 1) = eul_1;
    bg_hat(:, 1)    = bg_cur;
    bm_hat(:, 1)    = bm_cur;

    err_att_deg(1)      = quat_err_deg(q_cur, q_true(:, 1));
    d_eul1              = eul_1 - euler_true(:, 1);
    err_euler_deg(:, 1) = rad2deg(atan2(sin(d_eul1), cos(d_eul1)));

    p_diag1             = max(0.0, diag(P));
    sigma_att_deg(:, 1) = rad2deg(sqrt(p_diag1(1:3)));
    sigma_bg(:, 1)      = sqrt(p_diag1(4:6));
    sigma_bm(:, 1)      = sqrt(p_diag1(7:9));

    %% Main 9-State MEKF Loop (k = 2 .. N+1)
    for k = 2:num_pts
        % 1. Time Update (Propagate k-1 -> k)
        phi_hat  = atan2(A_hat(2, 3), A_hat(3, 3));
        w_bi_hat = w_gyro(:, k-1) - bg_cur;
        w_bo_hat = w_bi_hat + [0.0; wo * cos(phi_hat); -wo * sin(phi_hat)];

        % Exact exponential quaternion step
        q_cur = quat_mul(q_cur, rotvec_to_quat(w_bo_hat * dt));
        q_cur = q_cur / norm(q_cur);

        % 2nd-order discrete state transition matrix F = I + A_c*dt + 0.5*(A_c*dt)^2
        A_c(1:3, 1:3) = -skew3(w_bo_hat);
        Adt = A_c * dt;
        F   = I9 + Adt + 0.5 * (Adt * Adt);

        P = F * P * F' + Q_d;
        P = 0.5 * (P + P');

        % 2. Digital Sun Sensor Measurement Update (First when Available: Every sun_stride Steps in Sunlight)
        % Running Sun update before Magnetometer snaps large initial attitude errors onto
        % the bias-free Sun line before linearizing the Magnetometer Jacobian.
        if in_sun(k) && (k == 2 || mod(k - 1, sun_stride) == 0)
            A_hat  = quat_to_dcm(q_cur);
            s_pred = A_hat * sun_orb(:, k);
            nu_s   = sun_meas(:, k) - s_pred;

            H_s(:, 1:3) = skew3(s_pred);
            S_s         = H_s * P * H_s' + R_s;
            K_s         = (P * H_s') / S_s;
            dx_s        = K_s * nu_s;

            q_cur  = quat_mul(q_cur, rotvec_to_quat(dx_s(1:3)));
            q_cur  = q_cur / norm(q_cur);
            bg_cur = bg_cur + dx_s(4:6);
            bm_cur = bm_cur + dx_s(7:9);

            IKH_s = I9 - K_s * H_s;
            P     = IKH_s * P * IKH_s' + K_s * R_s * K_s';
            P     = 0.5 * (P + P');
        end

        % 3. Magnetometer Measurement Update (Every Step, 10 Hz)
        A_hat       = quat_to_dcm(q_cur);
        B_pred_body = A_hat * H_uT_all(:, k);
        y_m_pred    = B_pred_body + bm_cur;
        nu_m        = Bm_p(:, k) - y_m_pred;

        H_m(:, 1:3) = skew3(B_pred_body);
        S_m         = H_m * P * H_m' + R_m;
        K_m         = (P * H_m') / S_m;
        dx_m        = K_m * nu_m;

        q_cur  = quat_mul(q_cur, rotvec_to_quat(dx_m(1:3)));
        q_cur  = q_cur / norm(q_cur);
        bg_cur = bg_cur + dx_m(4:6);
        bm_cur = bm_cur + dx_m(7:9);

        IKH_m = I9 - K_m * H_m;
        P     = IKH_m * P * IKH_m' + K_m * R_m * K_m';
        P     = 0.5 * (P + P');

        % Enforce continuous quaternion hemisphere
        if dot(q_cur, q_hat(:, k-1)) < 0
            q_cur = -q_cur;
        end

        % 4. Store Posterior Estimates & Errors
        A_hat = quat_to_dcm(q_cur);
        eul_k = dcm_to_euler321(A_hat);

        q_hat(:, k)     = q_cur;
        euler_hat(:, k) = eul_k;
        bg_hat(:, k)    = bg_cur;
        bm_hat(:, k)    = bm_cur;

        err_att_deg(k)      = quat_err_deg(q_cur, q_true(:, k));
        d_eul               = eul_k - euler_true(:, k);
        err_euler_deg(:, k) = rad2deg(atan2(sin(d_eul), cos(d_eul)));

        p_diag              = max(0.0, diag(P));
        sigma_att_deg(:, k) = rad2deg(sqrt(p_diag(1:3)));
        sigma_bg(:, k)      = sqrt(p_diag(4:6));
        sigma_bm(:, k)      = sqrt(p_diag(7:9));
    end

    %% Summary Performance Metrics
    ss_mask     = (t >= 600.0);
    ss_sun_mask = ss_mask & in_sun;

    if any(ss_sun_mask)
        rms_att_sun_deg = sqrt(mean(err_att_deg(ss_sun_mask).^2));
    else
        rms_att_sun_deg = NaN;
    end

    if any(in_ecl)
        rms_att_ecl_deg = sqrt(mean(err_att_deg(in_ecl).^2));
    else
        rms_att_ecl_deg = NaN;
    end

    if any(ss_mask)
        rms_att_ss_deg = sqrt(mean(err_att_deg(ss_mask).^2));
    else
        rms_att_ss_deg = NaN;
    end

    final_bm_hat    = bm_hat(:, end);
    final_bm_err_uT = bm_hat(:, end) - cfg.base.b;
    final_bg_err    = bg_hat(:, end) - env.bg_true(:, end);

    %% Pack Output Struct
    mekf.t               = t;
    mekf.q_hat           = q_hat;
    mekf.euler_hat       = euler_hat;
    mekf.bg_hat          = bg_hat;
    mekf.bm_hat          = bm_hat;
    mekf.err_att_deg     = err_att_deg;
    mekf.err_euler_deg   = err_euler_deg;
    mekf.sigma_att_deg   = sigma_att_deg;
    mekf.sigma_bg        = sigma_bg;
    mekf.sigma_bm        = sigma_bm;
    mekf.rms_att_sun_deg = rms_att_sun_deg;
    mekf.rms_att_ecl_deg = rms_att_ecl_deg;
    mekf.rms_att_ss_deg  = rms_att_ss_deg;
    mekf.final_bm_hat    = final_bm_hat;
    mekf.final_bm_err_uT = final_bm_err_uT;
    mekf.final_bg_err    = final_bg_err;
end

%% Local Helper Functions

function S = skew3(v)
% SKEW3 3x3 skew-symmetric cross-product matrix [v]_x.
    S = [  0.0,  -v(3),  v(2); ...
          v(3),   0.0,  -v(1); ...
         -v(2),  v(1),   0.0];
end

function A = quat_to_dcm(q)
% QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion
% q = [q1; q2; q3; q4], matching Problem 2 / verify_simulation.m.
    q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4);
    A = [q1*q1 + q2*q2 - q3*q3 - q4*q4, 2.0*(q2*q3 + q1*q4),           2.0*(q2*q4 - q1*q3); ...
         2.0*(q2*q3 - q1*q4),           q1*q1 - q2*q2 + q3*q3 - q4*q4, 2.0*(q3*q4 + q1*q2); ...
         2.0*(q2*q4 + q1*q3),           2.0*(q3*q4 - q1*q2),           q1*q1 - q2*q2 - q3*q3 + q4*q4];
end

function q = quat_mul(qa, qb)
% QUAT_MUL Hamilton product qa (x) qb for scalar-first quaternions.
    q = [qa(1)*qb(1) - qa(2)*qb(2) - qa(3)*qb(3) - qa(4)*qb(4); ...
         qa(1)*qb(2) + qa(2)*qb(1) + qa(3)*qb(4) - qa(4)*qb(3); ...
         qa(1)*qb(3) - qa(2)*qb(4) + qa(3)*qb(1) + qa(4)*qb(2); ...
         qa(1)*qb(4) + qa(2)*qb(3) - qa(3)*qb(2) + qa(4)*qb(1)];
end

function dq = rotvec_to_quat(dtheta)
% ROTVEC_TO_QUAT Exact exponential map exp(0.5*dtheta) -> scalar-first unit quaternion.
    ang = norm(dtheta);
    if ang > 1e-8
        half_ang = 0.5 * ang;
        scale    = sin(half_ang) / ang;
        dq       = [cos(half_ang); scale * dtheta];
    else
        ang2 = ang * ang;
        dq   = [1.0 - 0.125 * ang2; (0.5 - ang2 / 48.0) * dtheta];
    end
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

function eul = dcm_to_euler321(A)
% DCM_TO_EULER321 Extracts 3-2-1 (ZYX) Euler angles [phi; theta; psi] [rad]
% from passive Orbit->Body DCM A = Rx(phi)*Ry(theta)*Rz(psi).
    phi   = atan2(A(2, 3), A(3, 3));
    theta = asin(max(-1.0, min(1.0, -A(1, 3))));
    psi   = atan2(A(1, 2), A(1, 1));
    eul   = [phi; theta; psi];
end

function err_deg = quat_err_deg(q_est, q_true)
% QUAT_ERR_DEG Exact sign-invariant 3D rotation angle error [deg] between
% scalar-first unit quaternions q_est and q_true via atan2.
    qs = q_est(1)*q_true(1) + q_est(2)*q_true(2) + ...
         q_est(3)*q_true(3) + q_est(4)*q_true(4);
    qv = [ q_est(1)*q_true(2) - q_est(2)*q_true(1) - q_est(3)*q_true(4) + q_est(4)*q_true(3); ...
           q_est(1)*q_true(3) + q_est(2)*q_true(4) - q_est(3)*q_true(1) - q_est(4)*q_true(2); ...
           q_est(1)*q_true(4) - q_est(2)*q_true(3) + q_est(3)*q_true(2) - q_est(4)*q_true(1)];
    err_deg = rad2deg(2.0 * atan2(norm(qv), abs(qs)));
end
