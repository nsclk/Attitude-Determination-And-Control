function params = config_params(n)
% CONFIG_PARAMS Centralized configuration for the LEO Satellite Attitude
% Dynamics & Magnetometer Simulation Project (Unified Problem 1-5).
%
% Usage:
%   params = config_params()     % Uses default optimal student number n = 6
%   params = config_params(n)    % Uses custom student sequence number n
%
% Note on default n = 6:
%   Sweep across n = 1..15 shows n = 6 minimizes max(|theta|) = 55.59 deg
%   (min|cos(theta)| = 0.565, maximum margin from +/-90 deg gimbal lock),
%   keeps MRP denominator (1 + q_scalar) >= 0.556 (continuous without jumps),
%   and gives an 83.0 deg polar LEO orbit at 512 km altitude (w0 = 0.001104 rad/s).

    if nargin < 1 || isempty(n)
        n = 6;
    end

    params.n = n;

    %% Time & Iteration Settings (Problem 1-5)
    params.N  = 54000;                  % Number of integration steps
    params.dt = 0.1;                    % Sample time [s]
    params.t  = (0:params.N) * params.dt; % Time vector [0, 5400] s (90 min)

    %% Problem 1: Initial Attitude Angles [rad] & Body Angular Velocities [rad/s]
    params.phi0   = -0.01  - 0.002  * n; % Roll  [rad]
    params.theta0 =  0.01  + 0.002  * n; % Pitch [rad]
    params.psi0   =  0.005 + 0.002  * n; % Yaw   [rad]

    params.wx0 = 0.0002 + 0.0001 * n;    % Body rate x [rad/s]
    params.wy0 = 0.0003 + 0.0001 * n;    % Body rate y [rad/s]
    params.wz0 = 0.0004 + 0.0001 * n;    % Body rate z [rad/s]

    %% Problem 1: Satellite Inertia Tensor (Principal Axes) & Disturbance Torque
    % Note: Problem 1 specification lists unit as m^4 (typographical); physical unit is kg*m^2.
    params.Jx = 2.1e-3;                 % [kg*m^2]
    params.Jy = 2.0e-3;                 % [kg*m^2]
    params.Jz = 1.9e-3;                 % [kg*m^2]

    params.w_orbit = 0.0011;            % Orbital angular velocity in Problem 1 [rad/s]
    params.NT      = 3.6e-10;           % Constant disturbance torque [N*m]

    % Singularity guard threshold for cos(theta) in Euler kinematics
    params.cos_theta_min = 1e-6;

    %% Problem 3: MRP Shadow-Set Protection Threshold
    params.mrp_enable_shadow = true;    % Switch to shadow set if ||p|| > 1 (or 1+q_s < tol)
    params.mrp_denom_tol     = 1e-6;

    %% Problem 4: Earth Magnetic Dipole Model Parameters
    params.Me      = 7.943e15;                       % Earth magnetic dipole moment [Wb*m]
    params.mu      = 3.98601e14;                     % Earth gravitational parameter [m^3/s^2]
    params.inc_deg = 80 + 0.5 * n;                   % Orbit inclination [deg]
    params.inc_rad = deg2rad(params.inc_deg);        % Orbit inclination [rad]
    params.we      = 7.29e-5;                        % Earth rotation rate [rad/s]
    params.eps_deg = 11.7;                           % Magnetic dipole tilt [deg]
    params.eps_rad = deg2rad(params.eps_deg);        % Magnetic dipole tilt [rad]
    params.R_earth = 6378.140;                       % Earth equatorial radius [km]
    params.alt_km  = 500 + 2 * n;                    % Orbit altitude [km]
    params.r0      = (params.R_earth + params.alt_km) * 1000; % Orbit radius [m]
    params.w0      = sqrt(params.mu / params.r0^3);  % Orbital rate from Kepler [rad/s]

    %% Problem 5: Magnetometer Measurement Model Parameters
    params.rng_seed  = 42;                           % Deterministic seed for reproducibility

    % Direction cosine model (dimensionless)
    params.sigma_mc  = 0.008;                        % White Gaussian noise std [-]
    params.b_c       = [0.04; 0.06; 0.08];           % Magnetometer bias vector [-]

    % Projection model [uT] (1 Wb/m^2 = 1 T = 1e6 uT)
    params.T_to_uT   = 1e6;
    params.sigma_m   = 1.66;                         % White Gaussian noise std [uT]
    params.b         = [3; 5; 6];                    % Magnetometer bias vector [uT]

    %% Output Directories
    project_root = fileparts(fileparts(mfilename('fullpath')));
    params.project_root = project_root;
    params.results_dir  = fullfile(project_root, 'results');
    params.figures_dir  = fullfile(params.results_dir, 'figures');
end
