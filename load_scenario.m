function [params, cfg, acfg, scen] = load_scenario(json_path)
% LOAD_SCENARIO Loads a schema-v1 JSON scenario specification and builds
% consistent Phase 1 (params), Phase 2 (cfg), and Phase 3 (acfg) structs
% with physical auto-derivations and isolated output directories under
% results/scenarios/<scen.id>/.
%
% Usage:
%   [params, cfg, acfg, scen] = load_scenario()
%   [params, cfg, acfg, scen] = load_scenario('3u_sso_earth_obs')
%   [params, cfg, acfg, scen] = load_scenario('scenarios/3u_sso_earth_obs.json')
%
% Physical Auto-Derivations:
%   - Orbit radius r0 = (R_earth + alt_km) * 1000 [m]
%   - Kepler orbital rate w0 = sqrt(mu / r0^3), w_orbit = w0 [rad/s]
%   - Time grid N = round(duration_s / dt_s), t = (0:N) * dt_s [s]
%   - Atmospheric density rho_atm = 5.0e-13 * exp(-(alt_km - 512) / 60)
%     when rho_atm_override is empty/null/non-positive
%   - Star Tracker Earth limb half-cone = asind(R_earth / (R_earth + alt_km))
%     and total Earth exclusion = half_cone + st_earth_koz_deg
%   - Fault schedule entries mapped onto cfg.fault1/2/3_* slots

    project_root = fileparts(mfilename('fullpath'));
    add_project_paths(project_root);

    if nargin < 1 || isempty(json_path)
        json_path = 'default_1u_leo_512km';
    end
    resolved_path = resolve_scenario_path(project_root, json_path);

    raw_text = fileread(resolved_path);
    scen = jsondecode(raw_text);

    % Ensure identifier and display metadata exist
    [~, stem, ~] = fileparts(resolved_path);
    scen.id = char(get_field_or(scen, 'id', stem));
    scen.name = char(get_field_or(scen, 'name', scen.id));
    scen.description = char(get_field_or(scen, 'description', ''));
    scen.schema_version = double(get_field_or(scen, 'schema_version', 1));
    scen.source_file = resolved_path;

    % Extract top-level groups
    orb  = get_field_or(scen, 'orbit', struct());
    sc   = get_field_or(scen, 'spacecraft', struct());
    init = get_field_or(scen, 'initial', struct());
    sens = get_field_or(scen, 'sensors', struct());
    flt  = get_field_or(scen, 'faults', struct());
    act  = get_field_or(scen, 'actuators', struct());
    ce   = get_field_or(scen, 'control_estimation', struct());
    prop = get_field_or(scen, 'propulsion', struct());

    %% 1. Build Phase 1 Baseline Struct (params) with Scenario Overrides
    n_seed = double(get_field_or(init, 'n_seed', 6));
    params = config_params(n_seed);

    % Time grid
    params.dt = double(get_field_or(orb, 'dt_s', params.dt));
    duration_s = double(get_field_or(orb, 'duration_s', params.N * params.dt));
    params.N  = max(1, round(duration_s / params.dt));
    params.t  = (0:params.N) * params.dt;

    % Orbit kinematics & magnetic dipole tilt
    params.alt_km  = double(get_field_or(orb, 'alt_km', params.alt_km));
    params.inc_deg = double(get_field_or(orb, 'inc_deg', params.inc_deg));
    params.inc_rad = deg2rad(params.inc_deg);
    params.eps_deg = double(get_field_or(orb, 'eps_deg', params.eps_deg));
    params.eps_rad = deg2rad(params.eps_deg);

    params.r0      = (params.R_earth + params.alt_km) * 1000.0;
    params.w0      = sqrt(params.mu / (params.r0^3));
    params.w_orbit = params.w0;

    % Spacecraft inertia tensor & constant disturbance torque
    J_diag = double(get_field_or(sc, 'J_diag_kgm2', [params.Jx; params.Jy; params.Jz]));
    J_diag = J_diag(:);
    params.Jx = J_diag(1);
    params.Jy = J_diag(2);
    params.Jz = J_diag(3);

    J_off = double(get_field_or(sc, 'J_offdiag_kgm2', [0.0; 0.0; 0.0]));
    J_off = J_off(:);
    params.J_offdiag = J_off;
    params.J_matrix = [ ...
        params.Jx, J_off(1),  J_off(2); ...
        J_off(1),  params.Jy, J_off(3); ...
        J_off(2),  J_off(3),  params.Jz];
    params.spacecraft_class = char(get_field_or(sc, 'class', '1U'));

    dist_enabled = logical(get_field_or(sc, 'disturbances_enabled', true));
    params.disturbances_enabled = dist_enabled;
    params.NT = double(get_field_or(sc, 'NT_const_Nm', params.NT));
    if ~dist_enabled
        params.NT = 0.0;
    end

    % Open-loop Problem 1 initial conditions
    ol_euler_deg = double(get_field_or(init, 'open_loop_euler_deg', ...
        rad2deg([params.phi0; params.theta0; params.psi0])));
    ol_euler_rad = deg2rad(ol_euler_deg(:));
    params.phi0   = ol_euler_rad(1);
    params.theta0 = ol_euler_rad(2);
    params.psi0   = ol_euler_rad(3);

    ol_w_deg_s = double(get_field_or(init, 'open_loop_w_deg_s', ...
        rad2deg([params.wx0; params.wy0; params.wz0])));
    ol_w_rad_s = deg2rad(ol_w_deg_s(:));
    params.wx0 = ol_w_rad_s(1);
    params.wy0 = ol_w_rad_s(2);
    params.wz0 = ol_w_rad_s(3);

    % Problem 5 magnetometer parameters
    params.rng_seed = double(get_field_or(sens, 'rng_seed', params.rng_seed));
    mag_bias_uT     = double(get_field_or(sens, 'mag_bias_uT', params.b));
    params.b        = mag_bias_uT(:);
    params.sigma_m  = double(get_field_or(sens, 'mag_sigma_uT', params.sigma_m));
    mag_bias_dc     = double(get_field_or(sens, 'mag_bias_dc', params.b_c));
    params.b_c      = mag_bias_dc(:);
    params.sigma_mc = double(get_field_or(sens, 'mag_sigma_dc', params.sigma_mc));

    % Isolated scenario output directories (leaves baseline results/ untouched)
    scen_dir = fullfile(project_root, 'results', 'scenarios', scen.id);
    params.project_root  = project_root;
    params.scenario_id   = scen.id;
    params.scenario_name = scen.name;
    params.results_dir   = scen_dir;
    params.figures_dir   = fullfile(scen_dir, 'figures');

    if ~exist(params.results_dir, 'dir')
        mkdir(params.results_dir);
    end

    %% 2. Build Phase 2 ADCS Configuration Struct (cfg)
    cfg = adcs_config(params);
    cfg.scenario_id      = scen.id;
    cfg.scenario_name    = scen.name;
    cfg.spacecraft_class = params.spacecraft_class;
    cfg.rng_seed         = params.rng_seed + 59; % 42 + 59 = 101 (baseline match)

    % Orbit & space environment
    cfg.igrf_year   = double(get_field_or(orb, 'igrf_year', cfg.igrf_year));
    cfg.igrf_stride = max(1, round(10.0 / params.dt));
    cfg.raan_deg    = double(get_field_or(orb, 'raan_deg', cfg.raan_deg));
    cfg.gmst0_deg   = double(get_field_or(orb, 'gmst0_deg', cfg.gmst0_deg));

    sun_eci = double(get_field_or(orb, 'sun_eci', cfg.sun_eci));
    sun_eci = sun_eci(:);
    sun_norm = norm(sun_eci);
    if sun_norm > 1e-12
        cfg.sun_eci = sun_eci / sun_norm;
    end

    % Auto-derive exponential LEO atmospheric density if override is empty/null/<=0
    rho_override = get_field_or(orb, 'rho_atm_override', []);
    if isempty(rho_override) || ~isnumeric(rho_override) || ...
            ~isscalar(rho_override) || ~isfinite(rho_override) || rho_override <= 0
        cfg.rho_atm = 5.0e-13 * exp(-(params.alt_km - 512.0) / 60.0);
    else
        cfg.rho_atm = double(rho_override);
    end

    % Spacecraft disturbance geometry
    cfg.sat_area   = double(get_field_or(sc, 'sat_area_m2', cfg.sat_area));
    r_cp           = double(get_field_or(sc, 'r_cp_m', cfg.r_cp));
    cfg.r_cp       = r_cp(:);
    cfg.C_D        = double(get_field_or(sc, 'C_D', cfg.C_D));
    cfg.q_refl     = double(get_field_or(sc, 'q_refl', cfg.q_refl));
    m_res          = double(get_field_or(sc, 'm_residual_Am2', cfg.m_residual));
    cfg.m_residual = m_res(:);
    cfg.disturbances_enabled = dist_enabled;

    if ~dist_enabled
        cfg.rho_atm    = 0.0;
        cfg.P_sun      = 0.0;
        cfg.m_residual = zeros(3, 1);
    end

    % Additional sensors (Sun sensor & MEMS gyroscope)
    cfg.sun_sigma_deg   = double(get_field_or(sens, 'sun_sigma_deg', cfg.sun_sigma_deg));
    cfg.sun_sigma_rad   = deg2rad(cfg.sun_sigma_deg);
    gyro_bias_deg_s     = double(get_field_or(sens, 'gyro_bias_deg_s', rad2deg(cfg.gyro_bias_init)));
    cfg.gyro_bias_init  = deg2rad(gyro_bias_deg_s(:));
    cfg.gyro_sigma_arw  = double(get_field_or(sens, 'gyro_sigma_arw_rad_s', cfg.gyro_sigma_arw));
    cfg.gyro_sigma_rrw  = double(get_field_or(sens, 'gyro_sigma_rrw', cfg.gyro_sigma_rrw));
    cfg.mekf_sun_stride = max(1, round(1.0 / params.dt));

    % MEKF & FDI tuning
    mekf_init_err = double(get_field_or(ce, 'mekf_init_err_deg', cfg.mekf_init_err_deg));
    cfg.mekf_init_err_deg = mekf_init_err(:);
    cfg.fdi_enabled       = logical(get_field_or(ce, 'fdi_enabled', true));
    cfg.fdi_axis_z_thresh = double(get_field_or(ce, 'fdi_axis_z_thresh', cfg.fdi_axis_z_thresh));
    cfg.fdi_r_inflate     = double(get_field_or(ce, 'fdi_r_inflate', cfg.fdi_r_inflate));
    cfg.fdi_win_len       = max(5, round(2.0 / params.dt));

    % Fault schedule mapping onto cfg.fault1/2/3_*
    cfg = apply_fault_schedule(cfg, flt, params.sigma_m);

    % Closed-loop control initial states, actuators, and gains
    cfg.ctrl_t_switch = double(get_field_or(ce, 't_switch_s', cfg.ctrl_t_switch));
    ctrl_eul_deg      = double(get_field_or(init, 'ctrl_euler_deg', cfg.ctrl_euler0_deg));
    cfg.ctrl_euler0_deg = ctrl_eul_deg(:);
    ctrl_w_deg_s      = double(get_field_or(init, 'ctrl_w_deg_s', rad2deg(cfg.ctrl_w0_tumble)));
    cfg.ctrl_w0_tumble = deg2rad(ctrl_w_deg_s(:));

    live_eul_deg       = double(get_field_or(init, 'live_euler_deg', [35.0; -25.0; 45.0]));
    cfg.live_euler0_deg = live_eul_deg(:);
    live_w_deg_s       = double(get_field_or(init, 'live_w_deg_s', [2.0; -1.5; 1.0]));
    cfg.live_w0_deg_s  = live_w_deg_s(:);
    cfg.live_mode      = char(get_field_or(init, 'live_mode', 'nadir'));
    h_rw_init_mNms     = double(get_field_or(init, 'h_rw_init_mNms', [0.0; 0.0; 0.0]));
    cfg.h_rw_init      = h_rw_init_mNms(:) * 1e-3;

    cfg.mtq_m_max = double(get_field_or(act, 'mtq_m_max_Am2', cfg.mtq_m_max));
    cfg.rw_T_max  = double(get_field_or(act, 'rw_T_max_mNm', cfg.rw_T_max * 1e3)) * 1e-3;
    cfg.rw_h_max  = double(get_field_or(act, 'rw_h_max_mNms', cfg.rw_h_max * 1e3)) * 1e-3;

    cfg.bdot_gain          = double(get_field_or(ce, 'bdot_gain', cfg.bdot_gain));
    cfg.pd_kp              = double(get_field_or(ce, 'pd_kp', cfg.pd_kp));
    cfg.pd_kd              = double(get_field_or(ce, 'pd_kd', cfg.pd_kd));
    cfg.dump_gain          = double(get_field_or(ce, 'dump_gain', cfg.dump_gain));
    cfg.slew_w_max_deg_s   = double(get_field_or(ce, 'slew_w_max_deg_s', 2.5));
    cfg.rate_limit_enabled = logical(get_field_or(ce, 'rate_limit_enabled', true));

    % Phase 7 Propulsion & Orbital Mechanics block (class-aware defaults if omitted)
    cfg.propulsion = parse_propulsion_block(prop, cfg.spacecraft_class);
    scen.propulsion = cfg.propulsion;

    cfg.base         = params;
    cfg.adcs_fig_dir = fullfile(scen_dir, 'adcs_figures');
    if ~exist(cfg.adcs_fig_dir, 'dir')
        mkdir(cfg.adcs_fig_dir);
    end

    %% 3. Build Phase 3 Advanced Configuration Struct (acfg)
    acfg = adv_config(cfg);

    st_b = double(get_field_or(sens, 'st_boresight_b', acfg.st_boresight_b));
    st_b = st_b(:);
    if norm(st_b) > 1e-12
        acfg.st_boresight_b = st_b / norm(st_b);
    end
    acfg.st_sigma_xy_arcsec = double(get_field_or(sens, 'st_sigma_xy_arcsec', acfg.st_sigma_xy_arcsec));
    acfg.st_sigma_z_arcsec  = double(get_field_or(sens, 'st_sigma_z_arcsec', acfg.st_sigma_z_arcsec));
    acfg.st_sigma_xy_rad    = deg2rad(acfg.st_sigma_xy_arcsec / 3600.0);
    acfg.st_sigma_z_rad     = deg2rad(acfg.st_sigma_z_arcsec / 3600.0);

    st_rate_hz          = double(get_field_or(sens, 'st_rate_hz', 2.0));
    acfg.st_rate_hz     = st_rate_hz;
    acfg.st_stride      = max(1, round(1.0 / (max(st_rate_hz, 1e-6) * params.dt)));
    acfg.st_sun_koz_deg = double(get_field_or(sens, 'st_sun_koz_deg', acfg.st_sun_koz_deg));
    acfg.st_earth_koz_deg  = double(get_field_or(sens, 'st_earth_koz_deg', acfg.st_earth_koz_deg));
    acfg.st_rate_max_deg_s = double(get_field_or(sens, 'st_rate_max_deg_s', acfg.st_rate_max_deg_s));
    acfg.st_rate_max_rad_s = deg2rad(acfg.st_rate_max_deg_s);

    % Auto-derived Earth limb half-cone & total exclusion cone
    acfg.st_earth_half_cone_deg = asind(min(1.0, params.R_earth / (params.R_earth + params.alt_km)));
    acfg.st_earth_excl_deg      = acfg.st_earth_half_cone_deg + acfg.st_earth_koz_deg;

    % Slew & UKF alignment
    acfg.slew_w_max_deg_s      = cfg.slew_w_max_deg_s;
    acfg.slew_w_max_rad_s      = deg2rad(acfg.slew_w_max_deg_s);
    acfg.rate_limit_enabled    = cfg.rate_limit_enabled;
    acfg.ukf_nom_init_err_deg  = cfg.mekf_init_err_deg;
    acfg.adv_fig_dir           = fullfile(scen_dir, 'advanced_figures');
    if ~exist(acfg.adv_fig_dir, 'dir')
        mkdir(acfg.adv_fig_dir);
    end
end

%% ========================================================================
%  Local Helper Functions
%  ========================================================================
function add_project_paths(project_root)
    sub_dirs = {'src', 'adcs', 'advanced_adcs', 'orbital_gnc'};
    for k = 1:numel(sub_dirs)
        d = fullfile(project_root, sub_dirs{k});
        if exist(d, 'dir') == 7
            addpath(d);
        end
    end
end

function pblk = parse_propulsion_block(prop, sc_class)
    sc_u = upper(strtrim(char(sc_class)));
    if strcmp(sc_u, '3U')
        def_m_dry    = 3.2;
        def_m_prop   = 0.80;
        def_chem_F   = 1.2;
        def_chem_isp = 225.0;
        def_elec_F   = 0.012;
        def_elec_isp = 1600.0;
        def_r_off    = [0.0; 0.0020; -0.0015];
    elseif strcmp(sc_u, '6U')
        def_m_dry    = 8.5;
        def_m_prop   = 2.50;
        def_chem_F   = 2.5;
        def_chem_isp = 230.0;
        def_elec_F   = 0.025;
        def_elec_isp = 1700.0;
        def_r_off    = [0.0; 0.0025; -0.0020];
    else
        def_m_dry    = 1.0;
        def_m_prop   = 0.35;
        def_chem_F   = 0.50;
        def_chem_isp = 220.0;
        def_elec_F   = 0.005;
        def_elec_isp = 1500.0;
        def_r_off    = [0.0; 0.0015; -0.0010];
    end

    ptype = lower(strtrim(char(get_field_or(prop, 'type', 'chemical'))));
    if ~strcmp(ptype, 'chemical') && ~strcmp(ptype, 'electric')
        ptype = 'chemical';
    end

    nozzle = double(get_field_or(prop, 'nozzle_dir_b', [-1.0; 0.0; 0.0]));
    nozzle = nozzle(:);
    if numel(nozzle) ~= 3 || norm(nozzle) < 1e-12
        nozzle = [-1.0; 0.0; 0.0];
    else
        nozzle = nozzle / norm(nozzle);
    end

    r_off = double(get_field_or(prop, 'r_thr_offset_m', def_r_off));
    r_off = r_off(:);
    if numel(r_off) ~= 3
        r_off = def_r_off;
    end

    pblk = struct( ...
        'type',               ptype, ...
        'm_dry_kg',           double(get_field_or(prop, 'm_dry_kg', def_m_dry)), ...
        'm_prop_kg',          double(get_field_or(prop, 'm_prop_kg', def_m_prop)), ...
        'chem_thrust_N',      double(get_field_or(prop, 'chem_thrust_N', def_chem_F)), ...
        'chem_isp_s',         double(get_field_or(prop, 'chem_isp_s', def_chem_isp)), ...
        'elec_thrust_N',      double(get_field_or(prop, 'elec_thrust_N', def_elec_F)), ...
        'elec_isp_s',         double(get_field_or(prop, 'elec_isp_s', def_elec_isp)), ...
        'nozzle_dir_b',       nozzle, ...
        'r_thr_offset_m',     r_off, ...
        'burn_align_tol_deg', double(get_field_or(prop, 'burn_align_tol_deg', 2.0)), ...
        'j2_j3_j4_enabled',   logical(get_field_or(prop, 'j2_j3_j4_enabled', true)), ...
        'reentry_alt_km',     double(get_field_or(prop, 'reentry_alt_km', 120.0)));
end

function resolved = resolve_scenario_path(project_root, spec)
    spec_chr = strtrim(char(spec));
    candidates = { ...
        spec_chr, ...
        fullfile(project_root, spec_chr), ...
        fullfile(project_root, 'scenarios', spec_chr), ...
        fullfile(project_root, 'scenarios', [spec_chr, '.json'])};

    resolved = '';
    for k = 1:numel(candidates)
        if exist(candidates{k}, 'file') == 2
            resolved = candidates{k};
            break;
        end
    end

    if isempty(resolved)
        error('load_scenario:FileNotFound', ...
            'Scenario JSON not found for "%s". Checked direct path and scenarios/%s.json.', ...
            spec_chr, spec_chr);
    end
end

function val = get_field_or(s, field_name, default_val)
    if isstruct(s) && isfield(s, field_name)
        tmp = s.(field_name);
        if ~isempty(tmp)
            val = tmp;
            return;
        end
    end
    val = default_val;
end

function cfg = apply_fault_schedule(cfg, flt, nominal_sigma_uT)
    faults_enabled = logical(get_field_or(flt, 'enabled', true));
    cfg.faults_enabled = faults_enabled;

    % Default all 3 slots to inactive until populated
    cfg.fault1_window = [Inf, Inf];
    cfg.fault1_axis   = 1;
    cfg.fault1_mag_uT = 0.0;

    cfg.fault2_window = [Inf, Inf];
    cfg.fault2_axis   = 2;

    cfg.fault3_window = [Inf, Inf];
    cfg.fault3_axis   = 3;
    cfg.fault3_std_uT = nominal_sigma_uT;

    if ~faults_enabled || ~isstruct(flt) || ~isfield(flt, 'schedule') || isempty(flt.schedule)
        return;
    end

    sched = flt.schedule;
    if isstruct(sched)
        n_entries = numel(sched);
        entries = cell(1, n_entries);
        for i = 1:n_entries
            entries{i} = sched(i);
        end
    elseif iscell(sched)
        entries = sched;
        n_entries = numel(entries);
    else
        return;
    end

    used_slots = [false, false, false];
    for i = 1:min(n_entries, 3)
        e = entries{i};
        if ~isstruct(e)
            continue;
        end
        ftype  = lower(strtrim(char(get_field_or(e, 'type', ''))));
        axis_i = max(1, min(3, round(double(get_field_or(e, 'axis', i)))));
        t_win  = [double(get_field_or(e, 't_start', Inf)), ...
                  double(get_field_or(e, 't_end',   Inf))];
        mag_i  = double(get_field_or(e, 'magnitude', 0.0));

        if strcmp(ftype, 'bias') && ~used_slots(1)
            cfg.fault1_window = t_win;
            cfg.fault1_axis   = axis_i;
            cfg.fault1_mag_uT = mag_i;
            used_slots(1) = true;
        elseif strcmp(ftype, 'stuck') && ~used_slots(2)
            cfg.fault2_window = t_win;
            cfg.fault2_axis   = axis_i;
            used_slots(2) = true;
        elseif strcmp(ftype, 'noise') && ~used_slots(3)
            cfg.fault3_window = t_win;
            cfg.fault3_axis   = axis_i;
            cfg.fault3_std_uT = mag_i;
            used_slots(3) = true;
        else
            % Fallback by order if custom type name is supplied
            if ~used_slots(1)
                cfg.fault1_window = t_win;
                cfg.fault1_axis   = axis_i;
                cfg.fault1_mag_uT = mag_i;
                used_slots(1) = true;
            elseif ~used_slots(2)
                cfg.fault2_window = t_win;
                cfg.fault2_axis   = axis_i;
                used_slots(2) = true;
            elseif ~used_slots(3)
                cfg.fault3_window = t_win;
                cfg.fault3_axis   = axis_i;
                cfg.fault3_std_uT = mag_i;
                used_slots(3) = true;
            end
        end
    end
end
