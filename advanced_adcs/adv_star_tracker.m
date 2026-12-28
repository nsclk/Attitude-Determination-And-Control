function st_sim = adv_star_tracker(acfg, q_true, w_bi_true, env)
% ADV_STAR_TRACKER Simulates a -Z_B Zenith-mounted CubeSat Star Tracker
% along an arbitrary attitude and angular rate trajectory with physical
% optical blinding constraints (Sun Keep-Out Zone, Earth Limb Keep-Out
% Zone, and high angular rate blur) and anisotropic arcsecond attitude noise.
%
% Conventions (100% consistent with Problem 1-5 and Phase 2 ADCS):
%   - Scalar-first unit quaternion q = [q1; q2; q3; q4] = [qs; qv]
%   - Passive Orbit->Body DCM:
%       A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
%   - Orbit frame +Z_o is nadir; Star Tracker boresight is -Z_B ([0; 0; -1])
%   - Multiplicative attitude noise:
%       q_st_meas = q_true (x) normalize([1; 0.5 * eta_st])
%       eta_st ~ N(0, diag([sigma_xy^2, sigma_xy^2, sigma_z^2]))
%
% Inputs:
%   acfg      - Phase 3 configuration struct from adv_config
%   q_true    - 4xN true scalar-first Orbit->Body unit quaternion trajectory
%   w_bi_true - 3xN true inertial body angular rate trajectory [rad/s]
%   env       - Space environment struct containing sun_orb (3xN), optional t & in_eclipse
%
% Output struct st_sim fields:
%   t, q_st_meas (4xN), valid (1xN logical), blind_sun (1xN logical),
%   blind_earth (1xN logical), blind_rate (1xN logical),
%   sun_ang_deg (1xN), nadir_ang_deg (1xN), rate_deg_s (1xN),
%   avail_pct, sun_blind_pct, earth_blind_pct, rate_blind_pct, earth_excl_deg

    rng(acfg.st_rng_seed, 'twister');

    num_pts = size(q_true, 2);
    if isfield(env, 't') && numel(env.t) >= num_pts
        t = env.t(1:num_pts);
    else
        t = (0:(num_pts - 1)) * acfg.base.dt;
    end

    has_eclipse = isfield(env, 'in_eclipse') && numel(env.in_eclipse) >= num_pts;

    % Star Tracker parameters & derived Earth limb exclusion angle
    b_body = acfg.st_boresight_b(:);
    b_body = b_body / norm(b_body);

    sigma_xy    = acfg.st_sigma_xy_rad;
    sigma_z     = acfg.st_sigma_z_rad;
    stride      = acfg.st_stride;
    sun_koz_deg = acfg.st_sun_koz_deg;
    rate_max    = acfg.st_rate_max_deg_s;

    R_earth_m           = acfg.base.R_earth * 1000.0;
    earth_half_cone_deg = asind(max(-1.0, min(1.0, R_earth_m / acfg.base.r0)));
    earth_excl_deg      = earth_half_cone_deg + acfg.st_earth_koz_deg;

    sun_orb = env.sun_orb;

    % Preallocate outputs
    q_st_meas     = zeros(4, num_pts);
    q_st_meas(1, :) = 1.0;
    valid         = false(1, num_pts);
    blind_sun     = false(1, num_pts);
    blind_earth   = false(1, num_pts);
    blind_rate    = false(1, num_pts);
    sun_ang_deg   = zeros(1, num_pts);
    nadir_ang_deg = zeros(1, num_pts);
    rate_deg_s    = zeros(1, num_pts);

    rad2deg_fac = 180.0 / pi;

    % Evaluate geometry, blinding flags, and 2 Hz measurements
    for k = 1:num_pts
        qk = q_true(:, k);
        qn = sqrt(qk(1)*qk(1) + qk(2)*qk(2) + qk(3)*qk(3) + qk(4)*qk(4));
        if qn > 1e-12
            qk = qk / qn;
        else
            qk = [1.0; 0.0; 0.0; 0.0];
        end

        % Passive Orbit->Body DCM A(q); transform boresight Body->Orbit via A'
        A_k   = quat_to_dcm(qk);
        b_orb = A_k' * b_body;

        % Angle from boresight to Sun unit vector in Orbit frame
        s_k     = sun_orb(:, k);
        cos_sun = max(-1.0, min(1.0, b_orb(1)*s_k(1) + b_orb(2)*s_k(2) + b_orb(3)*s_k(3)));
        ang_sun = acosd(cos_sun);
        sun_ang_deg(k) = ang_sun;

        % Angle from boresight to Nadir (+Z_o = [0; 0; 1])
        cos_nadir = max(-1.0, min(1.0, b_orb(3)));
        ang_nadir = acosd(cos_nadir);
        nadir_ang_deg(k) = ang_nadir;

        % Inertial body angular rate magnitude [deg/s]
        wk = w_bi_true(:, k);
        w_deg_s = rad2deg_fac * sqrt(wk(1)*wk(1) + wk(2)*wk(2) + wk(3)*wk(3));
        rate_deg_s(k) = w_deg_s;

        % Optical & kinematic blinding flags
        if has_eclipse && env.in_eclipse(k)
            is_sun_blind = false;
        else
            is_sun_blind = (ang_sun < sun_koz_deg);
        end
        is_earth_blind = (ang_nadir < earth_excl_deg);
        is_rate_blind  = (w_deg_s > rate_max);

        blind_sun(k)   = is_sun_blind;
        blind_earth(k) = is_earth_blind;
        blind_rate(k)  = is_rate_blind;

        % Valid measurement at 2 Hz cadence when all 3 blinding flags are clear
        if (mod(k - 1, stride) == 0) && ~(is_sun_blind || is_earth_blind || is_rate_blind)
            noise_rad = [sigma_xy * randn(); sigma_xy * randn(); sigma_z * randn()];
            dq_raw    = [1.0; 0.5 * noise_rad];
            dq        = dq_raw / sqrt(dq_raw(1)*dq_raw(1) + dq_raw(2)*dq_raw(2) + ...
                                      dq_raw(3)*dq_raw(3) + dq_raw(4)*dq_raw(4));
            qm = quat_mul(qk, dq);
            qm = qm / sqrt(qm(1)*qm(1) + qm(2)*qm(2) + qm(3)*qm(3) + qm(4)*qm(4));
            if (qm(1)*qk(1) + qm(2)*qk(2) + qm(3)*qk(3) + qm(4)*qk(4)) < 0.0
                qm = -qm;
            end
            q_st_meas(:, k) = qm;
            valid(k)        = true;
        else
            q_st_meas(:, k) = [1.0; 0.0; 0.0; 0.0];
            valid(k)        = false;
        end
    end

    % Availability and blinding duty-cycle statistics [%]
    unblinded       = ~(blind_sun | blind_earth | blind_rate);
    avail_pct       = 100.0 * mean(unblinded);
    sun_blind_pct   = 100.0 * mean(blind_sun);
    earth_blind_pct = 100.0 * mean(blind_earth);
    rate_blind_pct  = 100.0 * mean(blind_rate);

    % Pack output struct
    st_sim.t               = t;
    st_sim.q_st_meas       = q_st_meas;
    st_sim.valid           = valid;
    st_sim.blind_sun       = blind_sun;
    st_sim.blind_earth     = blind_earth;
    st_sim.blind_rate      = blind_rate;
    st_sim.sun_ang_deg     = sun_ang_deg;
    st_sim.nadir_ang_deg   = nadir_ang_deg;
    st_sim.rate_deg_s      = rate_deg_s;
    st_sim.avail_pct       = avail_pct;
    st_sim.sun_blind_pct   = sun_blind_pct;
    st_sim.earth_blind_pct = earth_blind_pct;
    st_sim.rate_blind_pct  = rate_blind_pct;
    st_sim.earth_excl_deg  = earth_excl_deg;
end

%% Local Helper Functions

function A = quat_to_dcm(q)
% QUAT_TO_DCM Passive Orbit->Body DCM from scalar-first unit quaternion q.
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
