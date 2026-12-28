function acfg = adv_config(cfg)
% ADV_CONFIG Phase 3 Advanced CubeSat ADCS configuration struct built
% directly on top of the verified Phase 2 ADCS configuration (adcs_config)
% and Phase 1 Problem 1-5 baseline parameters (config_params).
%
% Usage:
%   acfg = adv_config(cfg)   % Wraps existing cfg = adcs_config(params)
%   acfg = adv_config()      % Builds default cfg = adcs_config(config_params())
%
% Adds Phase 3 engineering parameters for:
%   1. -Z_B Zenith Star Tracker (10/50 arcsec accuracy, 2 Hz, Sun/Earth/Rate KOZ)
%   2. Crassidis-Markley USQUE (9-state UKF) vs 9-state MEKF stress benchmarks
%   3. Constrained MPC vs LQR vs Quaternion PD 120 deg agile slew benchmark
%   4. 100-run parallel closed-loop Monte Carlo dispersion campaign
%   5. Simulink flight model & malloc-free ANSI C99 SIL verification

    if nargin < 1 || isempty(cfg)
        cfg = adcs_config(config_params());
    end

    % Preserve all Phase 2 (cfg.*) and Phase 1 (cfg.base.*) parameters
    acfg = cfg;

    %% 1. Star Tracker Parameters (-Z_B Zenith Boresight)
    acfg.st_boresight_b     = [0.0; 0.0; -1.0];     % Zenith boresight in body frame [-]
    acfg.st_sigma_xy_arcsec = 10.0;                 % Cross-boresight 1-sigma [arcsec]
    acfg.st_sigma_z_arcsec  = 50.0;                 % Roll-about-boresight 1-sigma [arcsec]
    acfg.st_sigma_xy_rad    = deg2rad(acfg.st_sigma_xy_arcsec / 3600.0);
    acfg.st_sigma_z_rad     = deg2rad(acfg.st_sigma_z_arcsec / 3600.0);
    acfg.st_stride          = 5;                    % 2 Hz at dt = 0.1 s
    acfg.st_sun_koz_deg     = 30.0;                 % Sun Keep-Out Zone half-angle [deg]
    acfg.st_earth_koz_deg   = 25.0;                 % Earth limb clearance margin [deg]
    acfg.st_rate_max_deg_s  = 1.5;                  % High-rate blinding threshold [deg/s]
    acfg.st_rate_max_rad_s  = deg2rad(acfg.st_rate_max_deg_s);
    acfg.st_rng_seed        = cfg.rng_seed + 303;   % Deterministic Star Tracker RNG seed

    % Derived Earth angular half-cone (~67.8 deg at 512 km) & total nadir exclusion (~92.8 deg)
    R_earth_m               = cfg.base.R_earth * 1000.0;
    sin_earth               = max(-1.0, min(1.0, R_earth_m / cfg.base.r0));
    acfg.st_earth_half_cone_deg = asind(sin_earth);
    acfg.st_earth_excl_deg      = acfg.st_earth_half_cone_deg + acfg.st_earth_koz_deg;

    %% 2. UKF (Crassidis-Markley USQUE) vs MEKF Stress Parameters
    acfg.ukf_nom_init_err_deg    = [15.0; -10.0; 20.0]; % Nominal initial error (~26.9 deg)
    acfg.ukf_stress_init_err_deg = [60.0; -45.0; 55.0]; % Large nonlinear stress error (~95 deg)
    acfg.ukf_stress_P0_att_deg   = 60.0;                % Stress initial attitude 1-sigma [deg]
    acfg.ukf_stress_t_end        = 1800.0;              % Stress benchmark horizon [s]
    acfg.ukf_alpha               = 0.5;                 % Scaled unscented spread parameter
    acfg.ukf_beta                = 2.0;                 % Gaussian prior distribution parameter
    acfg.ukf_kappa               = 0.0;                 % Secondary scaling parameter
    acfg.ukf_a_mrp               = 1.0;                 % USQUE GRP parameter a
    acfg.ukf_f_mrp               = 4.0;                 % USQUE GRP scaling parameter f = 2*(a+1)

    %% 3. Agile 120 deg Slew Benchmark Parameters (MPC vs LQR vs PD)
    acfg.slew_dt          = 0.1;                    % Slew simulation sample time [s]
    acfg.slew_duration_s  = 180.0;                  % Slew maneuver duration [s]
    acfg.slew_angle_deg   = 120.0;                  % Large-angle retargeting slew [deg]
    slew_axis_raw         = [0.6; -0.5; 0.6245];
    acfg.slew_axis        = slew_axis_raw / norm(slew_axis_raw);
    acfg.slew_w_max_deg_s = 2.5;                    % Per-axis slew rate limit [deg/s]
    acfg.slew_w_max_rad_s = deg2rad(acfg.slew_w_max_deg_s);

    acfg.mpc_horizon_p    = 20;                     % MPC prediction horizon [steps]
    acfg.mpc_horizon_m    = 6;                      % MPC control horizon [steps]
    acfg.mpc_Q_att        = 120.0;                  % MPC attitude error weight
    acfg.mpc_Q_rate       = 15.0;                   % MPC angular rate weight
    acfg.mpc_R_u          = 1.0e4;                  % MPC control effort weight

    acfg.lqr_Q_att        = 80.0;                   % LQR attitude error weight
    acfg.lqr_Q_rate       = 10.0;                   % LQR angular rate weight
    acfg.lqr_R_u          = 1.0e6;                  % LQR control effort weight

    %% 4. Parallel Monte Carlo Dispersion Campaign Parameters (N = 100)
    acfg.mc_seed          = 2026;                   % Master Monte Carlo RNG seed
    acfg.mc_runs          = 100;                    % Number of Monte Carlo runs
    acfg.mc_dt            = 0.2;                    % Closed-loop MC step size [s]
    acfg.mc_t_end         = 3600.0;                 % Closed-loop MC duration [s]
    acfg.mc_t_switch      = 2600.0;                 % B-dot -> Nadir mode switch [s] (rotating-dipole decay margin)
    acfg.mc_t_ss_start    = 3000.0;                 % Steady-state metric window start [s]
    acfg.mc_w_range_deg_s = [3.0, 10.0];            % Initial tumbling speed range [deg/s]
    acfg.mc_J_diag_pct    = 0.15;                   % Principal inertia dispersion (+/-15%)
    acfg.mc_J_offdiag_pct = 0.05;                   % Off-diagonal inertia products (+/-5%)
    acfg.mc_sensor_pct    = 0.30;                   % Sensor bias & noise dispersion (+/-30%)
    acfg.mc_fault_window  = [600.0, 2800.0];        % Random fault start time range [s]
    acfg.mc_fault_dur_s   = 200.0;                  % Injected magnetometer fault duration [s]
    acfg.mc_fault_mag_uT  = 25.0;                   % Injected bias step magnitude [uT]

    %% 5. Simulink & Embedded ANSI C99 SIL Settings
    acfg.simulink_t_end      = 3600.0;              % Simulink closed-loop stop time [s]
    acfg.simulink_t_switch   = 1800.0;              % Simulink B-dot -> Nadir switch [s]
    acfg.sil_steps           = 2000;                % Closed-loop SIL verification steps (200 s)
    acfg.sil_tol             = 1.0e-11;             % Max acceptable MATLAB vs C99 abs diff
    acfg.cortex_m7_budget_ms = 100.0;               % 10 Hz real-time execution budget [ms]

    %% 6. Phase 3 Output Directory
    acfg.adv_fig_dir = fullfile(cfg.base.results_dir, 'advanced_figures');
    if ~exist(acfg.adv_fig_dir, 'dir')
        mkdir(acfg.adv_fig_dir);
    end
end
