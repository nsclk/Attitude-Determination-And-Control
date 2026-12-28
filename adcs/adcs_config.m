function cfg = adcs_config(params)
% ADCS_CONFIG Extended parameters for the Full CubeSat ADCS Engineering Suite
% built directly on top of the verified Problem 1-5 baseline parameters.
%
% Covers:
%   - Space environment (IGRF-13, Sun & Earth eclipse, disturbance torques)
%   - Additional sensors (Digital Sun Sensor, MEMS 3-axis Gyroscope)
%   - Static estimators (TRIAD, QUEST)
%   - 9-state MEKF (attitude + gyro bias + online magnetometer bias)
%   - FDI & Fault-Tolerant MEKF (3 injected magnetometer faults)
%   - Closed-loop Active Control (B-dot detumbling + RW/MTQ nadir pointing)

    cfg.base = params;
    cfg.rng_seed = 101;

    %% 1. Space Environment & Disturbance Torques (1U CubeSat at 512 km)
    cfg.igrf_year        = 2024.5;                  % Decimal year for IGRF-13
    cfg.igrf_stride      = 100;                     % Evaluate IGRF every 10 s, spline to 0.1 s
    cfg.raan_deg         = 25.0;                    % Right Ascension of Ascending Node [deg]
    cfg.gmst0_deg        = 15.0;                    % Initial Greenwich Mean Sidereal Time [deg]

    % Inertial Sun unit vector (chosen to produce a realistic ~35 min eclipse)
    s_raw = [0.78; 0.35; 0.518];
    cfg.sun_eci = s_raw / norm(s_raw);

    % 1U CubeSat physical geometry for environmental disturbance torques
    cfg.sat_area         = 0.01;                    % Face cross-section [m^2] (10x10 cm)
    cfg.r_cp             = [0.008; -0.006; 0.005];  % Center-of-pressure offset [m]
    cfg.rho_atm          = 5.0e-13;                 % Atmospheric density at ~512 km [kg/m^3]
    cfg.C_D              = 2.2;                     % Drag coefficient [-]
    cfg.P_sun            = 4.56e-6;                 % Solar radiation pressure at 1 AU [N/m^2]
    cfg.q_refl           = 0.35;                    % Surface reflectance factor [-]
    cfg.m_residual       = [1.0; -0.8; 0.5] * 1e-4; % Residual magnetic dipole [A*m^2]

    %% 2. Sensor Suite Parameters (Added to Problem 5 Magnetometer)
    % Digital Sun Sensor (available outside eclipse)
    cfg.sun_sigma_deg    = 0.5;                     % Angular noise 1-sigma [deg]
    cfg.sun_sigma_rad    = deg2rad(cfg.sun_sigma_deg);

    % MEMS 3-Axis Gyroscope (measures inertial body rate w_bi)
    cfg.gyro_bias_init   = [0.0020; -0.0015; 0.0010]; % True initial gyro bias [rad/s] (~0.1 deg/s)
    cfg.gyro_sigma_arw   = 2.0e-4;                    % Rate white noise std [rad/s]
    cfg.gyro_sigma_rrw   = 1.0e-6;                    % Bias random walk [rad/s^(3/2)]

    %% 3. 9-State Multiplicative EKF (MEKF) Tuning
    % State error vector: [dtheta(3); d_bg(3); d_bm(3)]  (bm in uT)
    cfg.mekf_init_err_deg = [15; -10; 20];          % Deliberate initial attitude error [deg]
    cfg.mekf_P0_att_deg   = 25.0;                   % Initial attitude 1-sigma [deg]
    cfg.mekf_P0_bg        = 0.005;                  % Initial gyro bias 1-sigma [rad/s]
    cfg.mekf_P0_bm        = 10.0;                   % Initial mag bias 1-sigma [uT]

    cfg.mekf_q_gyro       = (2.5e-4)^2;             % Attitude process noise [rad^2/s]
    cfg.mekf_q_bg         = (2.0e-6)^2;             % Gyro bias process noise [rad^2/s^3]
    cfg.mekf_q_bm         = (1.0e-4)^2;             % Mag bias process noise [uT^2/s]
    cfg.mekf_sun_stride   = 10;                     % Sun sensor update every 1.0 s (1 Hz)

    %% 4. Fault Detection, Isolation & Fault-Tolerant MEKF (FDI)
    % Three distinct realistic magnetometer fault windows [s]
    cfg.fault1_window = [1200, 1600];               % Fault 1: X-axis sudden bias jump
    cfg.fault1_axis   = 1;
    cfg.fault1_mag_uT = 25.0;                       % +25 uT step jump

    cfg.fault2_window = [2400, 2800];               % Fault 2: Y-axis stuck/frozen sensor (during eclipse!)
    cfg.fault2_axis   = 2;

    cfg.fault3_window = [4200, 4600];               % Fault 3: Z-axis noise degradation spike
    cfg.fault3_axis   = 3;
    cfg.fault3_std_uT = 25.0;                       % 15x nominal noise std

    % Chi-square & per-axis isolation thresholds
    cfg.fdi_chi2_thresh   = chi2inv(0.999, 3);      % 3-DoF NIS threshold (~16.266)
    cfg.fdi_axis_z_thresh = 3.5;                    % Per-axis |z_i| threshold
    cfg.fdi_win_len       = 20;                     % 2.0 s sliding window for variance/stuck check
    cfg.fdi_win_var_hi    = 2.8;                    % Normalized window variance fault threshold
    cfg.fdi_r_inflate     = 1e6;                    % Measurement variance inflation for isolated axis

    %% 5. Closed-Loop Active ADCS Control (B-Dot + Nadir Pointing)
    cfg.ctrl_t_switch     = 2200;                   % Switch from B-dot to Nadir pointing [s]
    cfg.ctrl_w0_tumble    = [0.08; -0.06; 0.05];    % High post-deployment tumbling rate [rad/s] (~6.4 deg/s)
    cfg.ctrl_euler0_deg   = [45; -35; 60];          % Large initial orientation error [deg]

    % Magnetorquers (3 orthogonal CubeSat coils)
    cfg.mtq_m_max         = 0.20;                   % Max magnetic dipole moment [A*m^2]
    cfg.bdot_gain         = 2.0e-5;                 % B-dot proportional gain [N*m*s]
    cfg.dump_gain         = 1.5e-3;                 % RW momentum dumping gain [1/s]

    % Miniature 3-Axis Reaction Wheels (CubeSat class)
    cfg.rw_T_max          = 1.0e-3;                 % Max reaction wheel torque [N*m]
    cfg.rw_h_max          = 15.0e-3;                % Max momentum storage [N*m*s]
    cfg.pd_kp             = 2.2e-4;                 % Attitude proportional gain [N*m]
    cfg.pd_kd             = 1.2e-3;                 % Angular rate derivative gain [N*m*s]

    %% Output Directory
    cfg.adcs_fig_dir = fullfile(params.results_dir, 'adcs_figures');
    if ~exist(cfg.adcs_fig_dir, 'dir')
        mkdir(cfg.adcs_fig_dir);
    end
end
