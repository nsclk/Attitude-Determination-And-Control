function env = adcs_space_environment(cfg, p1, p4)
% ADCS_SPACE_ENVIRONMENT Generates realistic LEO space environment and
% multi-sensor measurements coupled with the Problem 1-5 trajectory:
%   1. Circular LEO orbit position/velocity in ECI, ECEF, and Geodetic coords
%   2. Real IGRF-13 magnetic field (Aerospace Toolbox) vs Problem 4 Tilted Dipole
%   3. Sun vector in ECI/Orbit/Body frames + cylindrical Earth eclipse model
%   4. Digital Sun Sensor & MEMS 3-axis Gyroscope noisy/biased measurements
%   5. Physical disturbance torques: Gravity-Gradient, Aerodynamic Drag,
%      Solar Radiation Pressure (SRP), and Residual Magnetic Dipole

    rng(cfg.rng_seed, 'twister');

    p       = cfg.base;
    t       = p.t;
    num_pts = numel(t);
    dt      = p.dt;

    r0   = p.r0;
    w0   = p.w0;
    we   = p.we;
    inc  = p.inc_rad;
    raan = deg2rad(cfg.raan_deg);
    gmst0 = deg2rad(cfg.gmst0_deg);
    R_E_m = p.R_earth * 1000;
    v_orb = w0 * r0;

    %% 1. Circular LEO Orbit Kinematics (ECI, ECEF, Geodetic) & Orbit->ECI DCM
    % Argument of latitude u(t) = w0 * t
    u = w0 * t;
    cO = cos(raan); sO = sin(raan);
    ci = cos(inc);  si = sin(inc);
    cu = cos(u);    su = sin(u);

    % Unit vectors of Orbit Reference Frame expressed in ECI:
    %   o_x : along-track (velocity direction, +v_hat)
    %   o_y : negative orbit normal (-h_hat, consistent with pitch +w0)
    %   o_z : nadir (-r_hat, pointing toward Earth center)
    r_hat_eci = [cO*cu - sO*ci*su; ...
                 sO*cu + cO*ci*su; ...
                 si*su];
    v_hat_eci = [-cO*su - sO*ci*cu; ...
                 -sO*su + cO*ci*cu; ...
                  si*cu];
    h_hat_eci = [sO*si; -cO*si; ci] * ones(1, num_pts);

    r_eci = r0 * r_hat_eci;              % Satellite position in ECI [m]
    o_x   =  v_hat_eci;                  % Orbit frame x-axis in ECI
    o_y   = -h_hat_eci;                  % Orbit frame y-axis in ECI
    o_z   = -r_hat_eci;                  % Orbit frame z-axis in ECI (nadir)

    % Rotate ECI -> ECEF by Earth spin angle gmst(t)
    gmst = gmst0 + we * t;
    cg = cos(gmst); sg = sin(gmst);
    r_ecef = [ cg.*r_eci(1,:) + sg.*r_eci(2,:); ...
              -sg.*r_eci(1,:) + cg.*r_eci(2,:); ...
               r_eci(3,:)];

    % Spherical-Earth geodetic approximation for IGRF-13 lookup
    lat_rad = asin(max(-1, min(1, r_ecef(3,:) / r0)));
    lon_rad = atan2(r_ecef(2,:), r_ecef(1,:));
    lat_deg = rad2deg(lat_rad);
    lon_deg = rad2deg(lon_rad);
    alt_m   = (r0 - R_E_m) * ones(1, num_pts);

    %% 2. Real IGRF-13 Magnetic Field (Aerospace Toolbox) vs Problem 4 Dipole
    % Evaluate IGRF-13 on a 10 s grid (541 pts) and cubic-spline to 0.1 s
    idx_sub = unique([1:cfg.igrf_stride:num_pts, num_pts]);
    n_sub   = numel(idx_sub);

    [XYZ_nT, ~, ~, ~, ~] = igrfmagm(alt_m(idx_sub)', lat_deg(idx_sub)', ...
                                    lon_deg(idx_sub)', ...
                                    cfg.igrf_year * ones(n_sub, 1), 13);
    % XYZ_nT is N x 3 in local NED [North, East, Down] in nanotesla -> uT
    B_ned_uT_sub = (XYZ_nT / 1000)';  % 3 x n_sub [uT]

    % Transform local NED -> ECEF -> ECI -> Orbit Reference Frame at sub-grid
    B_orb_igrf_sub = zeros(3, n_sub);
    for m = 1:n_sub
        k = idx_sub(m);
        sl = sin(lat_rad(k)); cl = cos(lat_rad(k));
        sp = sin(lon_rad(k)); cp = cos(lon_rad(k));

        % NED -> ECEF rotation
        R_ned2ecef = [-sl*cp, -sp, -cl*cp; ...
                      -sl*sp,  cp, -cl*sp; ...
                       cl,      0, -sl];
        B_ecef = R_ned2ecef * B_ned_uT_sub(:, m);

        % ECEF -> ECI rotation
        R_ecef2eci = [cg(k), -sg(k), 0; ...
                      sg(k),  cg(k), 0; ...
                      0,      0,     1];
        B_eci = R_ecef2eci * B_ecef;

        % ECI -> Orbit frame [o_x, o_y, o_z]' * B_eci
        R_eci2orb = [o_x(:,k)'; o_y(:,k)'; o_z(:,k)'];
        B_orb_igrf_sub(:, m) = R_eci2orb * B_eci;
    end

    B_orb_igrf_uT = zeros(3, num_pts);
    for axis = 1:3
        B_orb_igrf_uT(axis, :) = interp1(t(idx_sub), B_orb_igrf_sub(axis, :), t, 'spline');
    end
    B_orb_igrf_mag_uT = sqrt(sum(B_orb_igrf_uT.^2, 1));
    B_orb_dip_uT      = p4.H * p.T_to_uT;
    B_orb_dip_mag_uT  = p4.H_mag * p.T_to_uT;

    % Compare IGRF-13 vs Problem 4 Dipole magnitude & angular difference
    igrf_mag_rmse_uT = sqrt(mean((B_orb_igrf_mag_uT - B_orb_dip_mag_uT).^2));
    cos_ang = sum((B_orb_igrf_uT ./ B_orb_igrf_mag_uT) .* p4.H_o, 1);
    igrf_dip_ang_deg = rad2deg(acos(max(-1, min(1, cos_ang))));

    %% 3. Sun Vector & Cylindrical Earth Shadow (Eclipse) Model
    s_eci = cfg.sun_eci;
    proj_sun = s_eci' * r_eci;                       % 1 x num_pts
    perp_vec = r_eci - s_eci * proj_sun;
    perp_dist = sqrt(sum(perp_vec.^2, 1));
    in_eclipse = (proj_sun < 0) & (perp_dist < R_E_m);
    in_sunlight = ~in_eclipse;

    % Sun unit vector in Orbit Frame and Body Frame
    sun_orb  = [sum(o_x .* s_eci, 1); ...
                sum(o_y .* s_eci, 1); ...
                sum(o_z .* s_eci, 1)];
    sun_body_true = zeros(3, num_pts);
    sun_body_meas = nan(3, num_pts);

    % Small-angle orthogonal noise for Digital Sun Sensor
    for k = 1:num_pts
        sb = p1.A(:, :, k) * sun_orb(:, k);
        sun_body_true(:, k) = sb;
        if in_sunlight(k)
            noise_vec = cfg.sun_sigma_rad * randn(3, 1);
            sb_noisy = sb + cross(noise_vec, sb);
            sun_body_meas(:, k) = sb_noisy / norm(sb_noisy);
        end
    end

    %% 4. MEMS 3-Axis Gyroscope Simulation (Inertial Body Rate w_bi)
    w_bi_true = [p1.wx; p1.wy; p1.wz];
    bg_true   = zeros(3, num_pts);
    bg_true(:, 1) = cfg.gyro_bias_init;
    for k = 1:num_pts-1
        bg_true(:, k+1) = bg_true(:, k) + cfg.gyro_sigma_rrw * sqrt(dt) * randn(3, 1);
    end
    gyro_noise = cfg.gyro_sigma_arw * randn(3, num_pts);
    w_gyro_meas = w_bi_true + bg_true + gyro_noise;

    %% 5. Realistic Environmental Disturbance Torques (Body Frame)
    J_mat = diag([p.Jx, p.Jy, p.Jz]);
    gg_coeff   = 3 * p.mu / (r0^3);
    aero_force = 0.5 * cfg.rho_atm * (v_orb^2) * cfg.C_D * cfg.sat_area;
    srp_force  = cfg.P_sun * (1 + cfg.q_refl) * cfg.sat_area;

    T_gg   = zeros(3, num_pts);
    T_aero = zeros(3, num_pts);
    T_srp  = zeros(3, num_pts);
    T_res  = zeros(3, num_pts);

    for k = 1:num_pts
        Ak = p1.A(:, :, k);
        % Nadir unit vector in body frame (orbit z-axis is nadir)
        n_b = Ak(:, 3);
        T_gg(:, k) = gg_coeff * cross(n_b, J_mat * n_b);

        % Velocity unit vector in body frame (orbit x-axis is along-track)
        v_b = Ak(:, 1);
        T_aero(:, k) = cross(cfg.r_cp, -aero_force * v_b);

        % Solar radiation pressure torque (zero in eclipse)
        if in_sunlight(k)
            T_srp(:, k) = cross(cfg.r_cp, -srp_force * sun_body_true(:, k));
        end

        % Residual magnetic dipole torque (using field in Tesla)
        B_b_T = Ak * p4.H(:, k);
        T_res(:, k) = cross(cfg.m_residual, B_b_T);
    end
    T_dist_total = T_gg + T_aero + T_srp + T_res;

    %% Pack Output Struct
    env.t                 = t;
    env.r_eci             = r_eci;
    env.r_ecef            = r_ecef;
    env.lat_deg           = lat_deg;
    env.lon_deg           = lon_deg;
    env.alt_m             = alt_m;
    env.o_x               = o_x;
    env.o_y               = o_y;
    env.o_z               = o_z;

    env.B_orb_igrf_uT     = B_orb_igrf_uT;
    env.B_orb_igrf_mag_uT = B_orb_igrf_mag_uT;
    env.B_orb_dip_uT      = B_orb_dip_uT;
    env.B_orb_dip_mag_uT  = B_orb_dip_mag_uT;
    env.igrf_mag_rmse_uT  = igrf_mag_rmse_uT;
    env.igrf_dip_ang_deg  = igrf_dip_ang_deg;

    env.sun_eci           = s_eci;
    env.sun_orb           = sun_orb;
    env.sun_body_true     = sun_body_true;
    env.sun_body_meas     = sun_body_meas;
    env.in_eclipse        = in_eclipse;
    env.in_sunlight       = in_sunlight;
    env.eclipse_duration  = sum(in_eclipse) * dt;

    env.w_bi_true         = w_bi_true;
    env.bg_true           = bg_true;
    env.w_gyro_meas       = w_gyro_meas;

    env.T_gg              = T_gg;
    env.T_aero            = T_aero;
    env.T_srp             = T_srp;
    env.T_res             = T_res;
    env.T_dist_total      = T_dist_total;
end
