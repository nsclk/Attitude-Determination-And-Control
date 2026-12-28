function out = export_3d_telemetry()
% EXPORT_3D_TELEMETRY Export verified MATLAB ADCS telemetry and high-res
% Earth albedo/specular textures for the Three.js 60 FPS WebGL simulator.
%
% Outputs:
%   out - Struct containing exported file paths, frame count, and sizes.
%
% Generated files under visualization/data/:
%   - mission_telemetry.json : 541-frame (dt = 10 s) verified telemetry
%   - earth_texture.png      : 2048x1024 photorealistic equirectangular RGB
%   - earth_spec.png         : 2048x1024 ocean specular mask (255 sea / 25 land)

    %% 1. Resolve Paths & Prepare Output Directory
    this_file = mfilename('fullpath');
    adcs_dir  = fileparts(this_file);
    proj_root = fileparts(adcs_dir);

    sim_mat_path  = fullfile(proj_root, 'results', 'simulation_results.mat');
    adcs_mat_path = fullfile(proj_root, 'results', 'adcs_suite_results.mat');
    out_dir       = fullfile(proj_root, 'visualization', 'data');

    if ~exist(sim_mat_path, 'file')
        error('export_3d_telemetry:MissingSimResults', ...
            'Required file not found: %s', sim_mat_path);
    end
    if ~exist(adcs_mat_path, 'file')
        error('export_3d_telemetry:MissingAdcsResults', ...
            'Required file not found: %s', adcs_mat_path);
    end
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end

    %% 2. Load Verified MATLAB Simulation & ADCS Suite Results
    sim_data  = load(sim_mat_path, 'p2', 'p4', 'params');
    adcs_data = load(adcs_mat_path, 'cfg', 'env', 'mekf', 'fdi', 'ctrl');

    p2     = sim_data.p2;
    p4     = sim_data.p4;
    params = sim_data.params;

    cfg  = adcs_data.cfg;
    env  = adcs_data.env;
    mekf = adcs_data.mekf;
    fdi  = adcs_data.fdi;
    ctrl = adcs_data.ctrl;

    %% 3. Subsample Timeline (stride = 100 -> dt = 10.0 s, 541 frames)
    t_full  = double(env.t(:)');
    num_all = numel(t_full);
    stride  = 100;
    idx     = 1:stride:num_all;
    if idx(end) ~= num_all
        idx = [idx, num_all];
    end

    t_sub      = t_full(idx);
    num_frames = numel(idx);
    dt_s       = t_sub(2) - t_sub(1);

    %% 4. Assemble Exact Telemetry Schema
    fault_windows = [ ...
        struct( ...
            'id',      'F1', ...
            'name',    'X-Axis Bias Step (+25 uT)', ...
            'axis',    double(cfg.fault1_axis - 1), ...
            't_start', double(cfg.fault1_window(1)), ...
            't_end',   double(cfg.fault1_window(2))), ...
        struct( ...
            'id',      'F2', ...
            'name',    'Y-Axis Stuck/Frozen (Eclipse)', ...
            'axis',    double(cfg.fault2_axis - 1), ...
            't_start', double(cfg.fault2_window(1)), ...
            't_end',   double(cfg.fault2_window(2))), ...
        struct( ...
            'id',      'F3', ...
            'name',    'Z-Axis Noise Spike (25 uT)', ...
            'axis',    double(cfg.fault3_axis - 1), ...
            't_start', double(cfg.fault3_window(1)), ...
            't_end',   double(cfg.fault3_window(2))) ...
    ];

    meta = struct();
    meta.n             = double(params.n);
    meta.dt_s          = double(dt_s);
    meta.num_frames    = double(num_frames);
    meta.duration_s    = double(t_sub(end) - t_sub(1));
    meta.R_earth_km    = double(params.R_earth);
    meta.alt_km        = double(params.alt_km);
    meta.inc_deg       = double(params.inc_deg);
    meta.gmst0_deg     = double(cfg.gmst0_deg);
    meta.we_rad_s      = double(params.we);
    meta.dip_tilt_deg  = double(params.eps_deg);
    meta.t_switch_s    = double(cfg.ctrl_t_switch);
    meta.true_bm_uT    = double(params.b(:)');
    meta.sun_eci       = double(env.sun_eci(:)');
    meta.fault_windows = fault_windows;

    mode1_mekf = struct();
    mode1_mekf.q_true    = double(p2.q(:, idx)');
    mode1_mekf.q_mekf    = double(mekf.q_hat(:, idx)');
    mode1_mekf.err_deg   = double(mekf.err_att_deg(idx));
    mode1_mekf.bm_hat_uT = double(mekf.bm_hat(:, idx)');

    mode2_ctrl = struct();
    mode2_ctrl.phase         = double(ctrl.phase(idx));
    mode2_ctrl.q_ctrl        = double(ctrl.q(:, idx)');
    mode2_ctrl.w_bi_rad_s    = double(ctrl.w_bi(:, idx)');
    mode2_ctrl.w_norm_deg_s  = double(ctrl.w_norm_deg_s(idx));
    mode2_ctrl.nadir_err_deg = double(ctrl.pointing_err_deg(idx));
    mode2_ctrl.m_mtq_Am2     = double(ctrl.m_mtq(:, idx)');
    mode2_ctrl.h_rw_mNms     = double((ctrl.h_rw(:, idx) * 1e3)');

    mode3_fdi = struct();
    mode3_fdi.err_naive_deg = double(fdi.err_naive_deg(idx));
    mode3_fdi.err_ft_deg    = double(fdi.err_ft_deg(idx));
    mode3_fdi.nis_ft        = double(fdi.nis_ft(idx));
    mode3_fdi.true_fault    = double(fdi.true_fault_mask(:, idx))';
    mode3_fdi.det_fault     = double(fdi.detected_fault_mask(:, idx))';

    payload = struct();
    payload.meta       = meta;
    payload.t          = t_sub;
    payload.gmst_rad   = double(deg2rad(cfg.gmst0_deg) + params.we * t_sub);
    payload.r_eci_km   = double((env.r_eci(:, idx) / 1000)');
    payload.o_x        = double(env.o_x(:, idx)');
    payload.o_y        = double(env.o_y(:, idx)');
    payload.o_z        = double(env.o_z(:, idx)');
    payload.lat_deg    = double(env.lat_deg(idx));
    payload.lon_deg    = double(env.lon_deg(idx));
    payload.in_eclipse = double(env.in_eclipse(idx));
    payload.B_orb_unit = double(p4.H_o(:, idx)');
    payload.B_mag_uT   = double(env.B_orb_dip_mag_uT(idx));
    payload.sun_orb    = double(env.sun_orb(:, idx)');
    payload.mode1_mekf = mode1_mekf;
    payload.mode2_ctrl = mode2_ctrl;
    payload.mode3_fdi  = mode3_fdi;

    %% 5. Write JSON Telemetry File
    json_path = fullfile(out_dir, 'mission_telemetry.json');
    json_str  = jsonencode(payload);

    fid = fopen(json_path, 'w');
    if fid < 0
        error('export_3d_telemetry:FileOpenFailed', ...
            'Unable to open file for writing: %s', json_path);
    end
    cleanup_fid = onCleanup(@() fclose(fid));
    fwrite(fid, json_str, 'char');
    clear cleanup_fid;

    %% 6. Generate 2048x1024 Earth Albedo & Ocean Specular Textures
    tex_path  = fullfile(out_dir, 'earth_texture.png');
    spec_path = fullfile(out_dir, 'earth_spec.png');
    tex_size  = build_earth_textures(tex_path, spec_path);

    %% 7. Return Summary Struct & Log Status
    json_info = dir(json_path);
    tex_info  = dir(tex_path);
    spec_info = dir(spec_path);

    out = struct();
    out.json_path          = json_path;
    out.earth_texture_path = tex_path;
    out.earth_spec_path    = spec_path;
    out.num_frames         = num_frames;
    out.dt_s               = dt_s;
    out.json_bytes         = json_info.bytes;
    out.texture_bytes      = tex_info.bytes;
    out.spec_bytes         = spec_info.bytes;
    out.texture_size       = tex_size;

    fprintf('[export_3d_telemetry] Exported %d frames (dt = %.1f s) -> %s (%.1f KB)\n', ...
        num_frames, dt_s, json_path, json_info.bytes / 1024);
    fprintf('[export_3d_telemetry] Saved %dx%d Earth albedo -> %s (%.1f KB)\n', ...
        tex_size(2), tex_size(1), tex_path, tex_info.bytes / 1024);
    fprintf('[export_3d_telemetry] Saved %dx%d Earth spec   -> %s (%.1f KB)\n', ...
        tex_size(2), tex_size(1), spec_path, spec_info.bytes / 1024);
end


function tex_size = build_earth_textures(tex_path, spec_path)
% BUILD_EARTH_TEXTURES Generate photorealistic 2048x1024 equirectangular
% Earth albedo RGB texture and matching ocean specular mask from topo.mat.

    S = load('topo.mat', 'topo');
    topo_raw = double(S.topo);  % 180x360: lat -90..+90, lon 0..360E

    % Shift longitude to -180..+180E and flip so row 1 is +90N (North Pole)
    topo_shift = circshift(topo_raw, 180, 2);
    topo_geo   = flipud(topo_shift);

    [n_lat_src, n_lon_src] = size(topo_geo);
    lon_src = linspace(-180 + 180 / n_lon_src, 180 - 180 / n_lon_src, n_lon_src);
    lat_src = linspace(90 - 90 / n_lat_src, -90 + 90 / n_lat_src, n_lat_src);

    % Seamless periodic wrap in longitude and antipodal continuation across poles
    % (strictly uniform 1 deg grid -> zero interp2 warnings and zero pole ringing)
    lon_pad  = [lon_src(end-1:end) - 360, lon_src, lon_src(1:2) + 360];
    topo_lon = [topo_geo(:, end-1:end), topo_geo, topo_geo(:, 1:2)];

    half_lon  = floor(n_lon_src / 2);
    north_row = circshift(topo_geo(1, :), half_lon, 2);
    south_row = circshift(topo_geo(end, :), half_lon, 2);
    north_pad = [north_row(end-1:end), north_row, north_row(1:2)];
    south_pad = [south_row(end-1:end), south_row, south_row(1:2)];

    topo_pad  = [north_pad; topo_lon; south_pad];
    lat_step  = 180 / n_lat_src;
    lat_pad   = [lat_src(1) + lat_step, lat_src, lat_src(end) - lat_step];

    % Convert latitude to monotonically increasing uniform colatitude (-0.5..180.5 deg)
    colat_pad = 90 - lat_pad;

    % Upsample smoothly to 1024 (H) x 2048 (W)
    H = 1024;
    W = 2048;
    lon_q   = linspace(-180 + 180 / W, 180 - 180 / W, W);
    lat_q   = linspace(90 - 90 / H, -90 + 90 / H, H)';
    colat_q = 90 - lat_q;

    [LON_Q, COLAT_Q] = meshgrid(lon_q, colat_q);
    LAT_Q   = 90 - COLAT_Q;
    abs_lat = abs(LAT_Q);

    elev = interp2(lon_pad, colat_pad, topo_pad, LON_Q, COLAT_Q, 'cubic');
    elev(isnan(elev)) = -2000;

    is_sea  = elev < 0;
    is_land = ~is_sea;

    R = zeros(H, W);
    G = zeros(H, W);
    B = zeros(H, W);

    %% Ocean Bathymetry Ramp (deep abyssal blue -> shelf turquoise)
    sea_bp = [-8000, -4800, -2800, -1200, -300, -50, 0];
    sea_r  = [0.010, 0.018, 0.032, 0.052, 0.080, 0.118, 0.150];
    sea_g  = [0.042, 0.082, 0.145, 0.225, 0.340, 0.475, 0.545];
    sea_b  = [0.145, 0.240, 0.355, 0.460, 0.560, 0.630, 0.665];

    e_sea = max(sea_bp(1), min(sea_bp(end), elev(is_sea)));
    R(is_sea) = interp1(sea_bp, sea_r, e_sea, 'pchip');
    G(is_sea) = interp1(sea_bp, sea_g, e_sea, 'pchip');
    B(is_sea) = interp1(sea_bp, sea_b, e_sea, 'pchip');

    %% Land Topography Ramp (coastal green -> olive -> ochre -> gray -> snow)
    land_bp = [0, 150, 500, 1150, 2100, 3400, 4700, 6500];
    land_r  = [0.110, 0.175, 0.320, 0.545, 0.605, 0.525, 0.610, 0.945];
    land_g  = [0.355, 0.415, 0.445, 0.475, 0.465, 0.490, 0.615, 0.960];
    land_b  = [0.135, 0.165, 0.210, 0.285, 0.315, 0.465, 0.640, 0.985];

    e_land = max(land_bp(1), min(land_bp(end), elev(is_land)));
    r_l = interp1(land_bp, land_r, e_land, 'pchip');
    g_l = interp1(land_bp, land_g, e_land, 'pchip');
    b_l = interp1(land_bp, land_b, e_land, 'pchip');

    % Subtropical arid biome modulation (Sahara, Arabia, Outback, SW basins)
    lat_l  = abs_lat(is_land);
    arid_w = 0.55 * exp(-((lat_l - 23.5) / 9.5).^2) .* max(0, 1 - e_land / 2200);
    r_l    = r_l .* (1 - arid_w) + 0.775 * arid_w;
    g_l    = g_l .* (1 - arid_w) + 0.655 * arid_w;
    b_l    = b_l .* (1 - arid_w) + 0.430 * arid_w;

    % Boreal conifer tint (52..68 deg latitude)
    boreal_w = 0.30 * exp(-((lat_l - 59.0) / 7.5).^2) .* max(0, 1 - e_land / 1800);
    r_l = r_l .* (1 - boreal_w) + 0.145 * boreal_w;
    g_l = g_l .* (1 - boreal_w) + 0.275 * boreal_w;
    b_l = b_l .* (1 - boreal_w) + 0.165 * boreal_w;

    % High alpine snowline (latitude-adjusted, preserves rocky mid-mountain slopes)
    snow_line = max(1800, 4800 - 30 * lat_l);
    snow_w    = max(0, min(1, (e_land - snow_line) / 1400));
    r_l = r_l .* (1 - snow_w) + 0.935 * snow_w;
    g_l = g_l .* (1 - snow_w) + 0.955 * snow_w;
    b_l = b_l .* (1 - snow_w) + 0.985 * snow_w;

    R(is_land) = r_l;
    G(is_land) = g_l;
    B(is_land) = b_l;

    %% Subtle NW Topographic Hillshade Relief on Land
    [gx, gy] = gradient(elev);
    slope_n  = (gx * (-0.7071) + gy * (-0.7071)) / 220;
    shade    = 1.0 + 0.09 * tanh(slope_n);
    R(is_land) = R(is_land) .* shade(is_land);
    G(is_land) = G(is_land) .* shade(is_land);
    B(is_land) = B(is_land) .* shade(is_land);

    %% Bright White Polar Ice Caps (|lat| > 72 deg + Antarctica / Greenland)
    ice_land_w = max(0, min(1, (abs_lat - 70.0) / 5.0));
    ice_land_m = is_land & (ice_land_w > 0);
    w_il = ice_land_w(ice_land_m);
    R(ice_land_m) = R(ice_land_m) .* (1 - w_il) + 0.930 * w_il;
    G(ice_land_m) = G(ice_land_m) .* (1 - w_il) + 0.958 * w_il;
    B(ice_land_m) = B(ice_land_m) .* (1 - w_il) + 0.990 * w_il;

    % Polar sea ice cap for |lat| > 72 deg (smooth blend 72..79 deg)
    ice_sea_w = max(0, min(1, (abs_lat - 72.0) / 7.0)) * 0.92;
    ice_sea_m = is_sea & (ice_sea_w > 0);
    w_is = ice_sea_w(ice_sea_m);
    R(ice_sea_m) = R(ice_sea_m) .* (1 - w_is) + 0.885 * w_is;
    G(ice_sea_m) = G(ice_sea_m) .* (1 - w_is) + 0.935 * w_is;
    B(ice_sea_m) = B(ice_sea_m) .* (1 - w_is) + 0.985 * w_is;

    rgb = cat(3, ...
        max(0, min(1, R)), ...
        max(0, min(1, G)), ...
        max(0, min(1, B)));
    imwrite(uint8(round(255 * rgb)), tex_path);

    %% Ocean Specular Mask (255 over oceans topo < 0, 25 over land topo >= 0)
    spec_mask = uint8(25 * ones(H, W));
    spec_mask(is_sea) = uint8(255);
    imwrite(spec_mask, spec_path);

    tex_size = [H, W];
end
