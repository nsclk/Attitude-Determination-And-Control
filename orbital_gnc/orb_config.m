function ocfg = orb_config(scenario_spec)
% ORB_CONFIG Centralized configuration for Phase 7 6-DoF Coupled Orbital
% Mechanics, Dual Propulsion (Chemical + Electric Ion) & Autonomous GNC.
%
% Builds directly on load_scenario() so all spacecraft geometry, inertia,
% orbit parameters, ADCS actuator limits, and the locked "propulsion" JSON
% block stay 100% consistent across MATLAB and Three.js.
%
% Usage:
%   ocfg = orb_config()                       % default_1u_leo_512km
%   ocfg = orb_config('3u_sso_earth_obs')     % 3U SSO 600 km
%   ocfg = orb_config('iss_400km_high_drag')  % 1U ISS 408 km

    if nargin < 1 || isempty(scenario_spec)
        scenario_spec = 'default_1u_leo_512km';
    end

    [params, cfg, acfg, scen] = load_scenario(scenario_spec);

    ocfg = struct();
    ocfg.scenario_id      = scen.id;
    ocfg.scenario_name    = scen.name;
    ocfg.spacecraft_class = cfg.spacecraft_class;
    ocfg.params           = params;
    ocfg.cfg              = cfg;
    ocfg.acfg             = acfg;
    ocfg.scen             = scen;

    %% 1. High-Fidelity Astrodynamics & Geopotential Constants (WGS-84 / EGM)
    ocfg.mu     = 3.98601e14;         % Earth gravitational parameter [m^3/s^2]
    ocfg.R_E    = 6378140.0;          % Earth equatorial radius [m]
    ocfg.R_E_km = 6378.140;           % Earth equatorial radius [km]
    ocfg.g0     = 9.80665;            % Standard gravity [m/s^2]
    ocfg.we     = 7.292115e-5;        % Earth sidereal rotation rate [rad/s]
    ocfg.J2     = 1.08262668e-3;      % 2nd zonal harmonic (oblateness) [-]
    ocfg.J3     = -2.53265648e-6;     % 3rd zonal harmonic (pear-shape) [-]
    ocfg.J4     = -1.61962159e-6;     % 4th zonal harmonic [-]

    %% 2. Space Environment & Magnetic Dipole Parameters
    ocfg.Me           = params.Me;                 % Earth dipole moment [T*m^3]
    ocfg.eps_rad      = params.eps_rad;            % Magnetic dipole tilt [rad]
    ocfg.gmst0_rad    = deg2rad(cfg.gmst0_deg);    % Initial GMST [rad]
    ocfg.sun_eci      = cfg.sun_eci(:);            % Unit Sun vector in ECI [-]
    ocfg.P_sun        = cfg.P_sun;                 % SRP pressure at 1 AU [N/m^2]
    ocfg.sat_area     = cfg.sat_area;              % Cross-sectional area [m^2]
    ocfg.r_cp         = cfg.r_cp(:);               % Center of pressure offset [m]
    ocfg.C_D          = cfg.C_D;                   % Drag coefficient [-]
    ocfg.q_refl       = cfg.q_refl;                % SRP reflectance factor [-]
    ocfg.m_residual   = cfg.m_residual(:);         % Residual dipole [A*m^2]
    ocfg.alt0_km      = params.alt_km;             % Initial circular altitude [km]
    ocfg.inc0_deg     = params.inc_deg;            % Initial inclination [deg]
    ocfg.raan0_deg    = cfg.raan_deg;              % Initial RAAN [deg]

    %% 3. Dual Propulsion, Variable Mass & Variable Inertia Model
    prop = cfg.propulsion;
    ocfg.propulsion         = prop;
    ocfg.prop_type          = prop.type;
    ocfg.m_dry_kg           = prop.m_dry_kg;
    ocfg.m_prop0_kg         = prop.m_prop_kg;
    ocfg.m_wet0_kg          = prop.m_dry_kg + prop.m_prop_kg;
    ocfg.chem_thrust_N      = prop.chem_thrust_N;
    ocfg.chem_isp_s         = prop.chem_isp_s;
    ocfg.elec_thrust_N      = prop.elec_thrust_N;
    ocfg.elec_isp_s         = prop.elec_isp_s;
    ocfg.nozzle_dir_b       = prop.nozzle_dir_b(:);
    ocfg.u_thr_b            = -ocfg.nozzle_dir_b / norm(ocfg.nozzle_dir_b);
    ocfg.r_thr_offset_m     = prop.r_thr_offset_m(:);
    ocfg.burn_align_tol_deg = prop.burn_align_tol_deg;
    ocfg.j2_j3_j4_enabled   = prop.j2_j3_j4_enabled;
    ocfg.reentry_alt_km     = prop.reentry_alt_km;

    % Variable inertia J(m) = J_dry + (m_prop / m_prop0) * J_prop
    % with J_prop = 0.20 * J_wet and J_dry = 0.80 * J_wet
    J_wet = [params.Jx; params.Jy; params.Jz];
    ocfg.J_wet_vec  = J_wet;
    ocfg.J_dry_vec  = 0.80 * J_wet;
    ocfg.J_prop_vec = 0.20 * J_wet;

    %% 4. Coupled 6-DoF ADCS Actuators & Burn-Mode Controller Gains
    ocfg.mtq_m_max = cfg.mtq_m_max;
    ocfg.rw_T_max  = cfg.rw_T_max;
    ocfg.rw_h_max  = cfg.rw_h_max;
    ocfg.pd_kp     = cfg.pd_kp;
    ocfg.pd_kd     = cfg.pd_kd;
    ocfg.dump_gain = cfg.dump_gain;

    % High-bandwidth burn-mode PD gains scaled cleanly to spacecraft inertia
    J_scale = mean(J_wet) / 0.0020;
    ocfg.burn_kp            = 0.080 * J_scale;     % Burn attitude stiffness [N*m]
    ocfg.burn_kd            = 0.018 * J_scale;     % Burn rate damping [N*m*s]
    ocfg.slew_w_max_rad_s   = deg2rad(6.0);        % Agile burn slew rate limit [rad/s]
    ocfg.burn_roll_rate_rad = deg2rad(25.0);       % BBQ thrust-axis roll during high-thrust chem burns
    ocfg.chem_roll_F_thresh = 0.05;                % Threshold [N] above which BBQ roll activates

    %% 5. Output Directories
    project_root     = params.project_root;
    ocfg.project_root = project_root;
    ocfg.results_dir  = fullfile(project_root, 'results');
    ocfg.fig_dir      = fullfile(ocfg.results_dir, 'orbital_figures');
    ocfg.mat_path     = fullfile(ocfg.results_dir, 'orbital_gnc_results.mat');

    if ~exist(ocfg.results_dir, 'dir')
        mkdir(ocfg.results_dir);
    end
    if ~exist(ocfg.fig_dir, 'dir')
        mkdir(ocfg.fig_dir);
    end
end
