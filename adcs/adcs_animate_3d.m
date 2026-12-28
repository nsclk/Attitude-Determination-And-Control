function anim_info = adcs_animate_3d(cfg, p2, p4, env, mekf, varargin)
% ADCS_ANIMATE_3D Mission-Control-Grade 3D CubeSat Attitude & LEO Orbit
% Simulator with Interactive Telemetry HUD, Rotating Textured Earth,
% 3D Umbra Shadow Cylinder, Tilted Dipole Field Lines, and Media Exports.
%
% Usage (Backwards-Compatible):
%   anim_info = adcs_animate_3d(cfg, p2, p4, env, mekf, ctrl, open_window, export_media)
%   anim_info = adcs_animate_3d(cfg, p2, p4, env, mekf, open_window)   % Legacy 6-arg call
%
% Inputs:
%   cfg          - ADCS configuration struct from adcs_config
%   p2           - Problem 2 scalar-first unit quaternion truth struct (p2.q)
%   p4           - Problem 4 tilted dipole magnetic field struct (p4.H_o)
%   env          - Space environment struct from adcs_space_environment
%   mekf         - 9-state MEKF estimator struct from adcs_mekf_estimator
%   ctrl         - (Optional) Closed-loop active control struct from adcs_active_control
%   open_window  - (Optional, default true) Keep interactive simulator window open
%   export_media - (Optional, default true) Export GIF, MP4, and 2 high-res PNGs
%
% Outputs:
%   anim_info - Struct with fields:
%       gif_path, mp4_path, snapshot_path, snapshot_ctrl_path,
%       num_frames_gif, num_frames_mp4, num_frames, fig_handle

    %% 1. Parse Backwards-Compatible Arguments
    ctrl         = [];
    open_window  = true;
    export_media = true;

    if numel(varargin) == 1
        arg1 = varargin{1};
        if islogical(arg1) || (isnumeric(arg1) && isscalar(arg1))
            open_window = logical(arg1);
        elseif isstruct(arg1)
            ctrl = arg1;
        end
    elseif numel(varargin) >= 2
        if isstruct(varargin{1})
            ctrl = varargin{1};
        end
        if ~isempty(varargin{2})
            open_window = logical(varargin{2});
        end
        if numel(varargin) >= 3 && ~isempty(varargin{3})
            export_media = logical(varargin{3});
        end
    end

    has_ctrl = isstruct(ctrl) && isfield(ctrl, 'q') && ~isempty(ctrl.q);

    if ~exist(cfg.adcs_fig_dir, 'dir')
        mkdir(cfg.adcs_fig_dir);
    end

    gif_path           = fullfile(cfg.adcs_fig_dir, 'adcs_3d_animation.gif');
    mp4_path           = fullfile(cfg.adcs_fig_dir, 'adcs_3d_mission.mp4');
    snapshot_path      = fullfile(cfg.adcs_fig_dir, 'adcs_06_3d_snapshot.png');
    snapshot_ctrl_path = fullfile(cfg.adcs_fig_dir, 'adcs_07_3d_control_eclipse.png');

    %% 2. Precompute Mission Kinematics, Frame Schedules & Telemetry Traces
    t       = env.t(:)';
    num_pts = numel(t);
    R_E     = cfg.base.R_earth; % 6378.140 km
    s_eci   = env.sun_eci(:);
    s_eci   = s_eci / norm(s_eci);

    gmst0_rad = deg2rad(cfg.gmst0_deg);
    gmst_vec  = gmst0_rad + cfg.base.we * t;

    % Sub-satellite geodetic coordinates fallback
    if isfield(env, 'lat_deg') && isfield(env, 'lon_deg')
        lat_deg = env.lat_deg(:)';
        lon_deg = env.lon_deg(:)';
    else
        r_norm  = sqrt(sum(env.r_eci.^2, 1));
        lat_deg = rad2deg(asin(max(-1, min(1, env.r_eci(3, :) ./ r_norm))));
        lon_deg = rad2deg(atan2(env.r_eci(2, :), env.r_eci(1, :)));
    end

    % Frame schedules for media export: 120 frames Mode 1 + 120 frames Mode 2
    frame_idx_m1 = round(linspace(1, num_pts, 120));
    frame_idx_m2 = round(linspace(1, num_pts, 120));
    num_gif      = numel(frame_idx_m1);

    % Select Mode 1 high-res sunlit snapshot (converged, max B vs Sun separation)
    cand_m1 = find(env.in_sunlight(frame_idx_m1) & (t(frame_idx_m1) >= 900));
    if ~isempty(cand_m1)
        best_sep   = -1;
        snap_m1_fi = cand_m1(end);
        for ci = 1:numel(cand_m1)
            fi  = cand_m1(ci);
            kc  = frame_idx_m1(fi);
            sep = norm(cross(p4.H_o(:, kc), env.sun_orb(:, kc)));
            if sep > best_sep
                best_sep   = sep;
                snap_m1_fi = fi;
            end
        end
    else
        sun_f = find(env.in_sunlight(frame_idx_m1));
        if ~isempty(sun_f)
            snap_m1_fi = sun_f(end);
        else
            snap_m1_fi = num_gif;
        end
    end

    % Select Mode 2 Active Control + Eclipse snapshot (shortly after Phase B switch)
    if has_ctrl
        t_sw    = cfg.ctrl_t_switch;
        cand_m2 = find(env.in_eclipse(frame_idx_m2) & ...
                       (t(frame_idx_m2) >= t_sw + 60) & ...
                       (t(frame_idx_m2) <= t_sw + 600));
        if ~isempty(cand_m2)
            snap_m2_fi = cand_m2(min(2, numel(cand_m2)));
        else
            cand_m2_p2 = find(t(frame_idx_m2) >= t_sw + 120);
            if ~isempty(cand_m2_p2)
                snap_m2_fi = cand_m2_p2(1);
            else
                snap_m2_fi = round(0.55 * numel(frame_idx_m2));
            end
        end
    else
        ecl_f = find(env.in_eclipse(frame_idx_m1));
        if ~isempty(ecl_f)
            snap_m2_fi = ecl_f(round(numel(ecl_f) / 2));
        else
            snap_m2_fi = round(num_gif / 2);
        end
    end

    % Precompute Body +Z_B boresight tip trajectory in Orbit Frame for fading ribbon
    z_tip_m1 = 1.46 * quat_z_body_in_orb(p2.q);
    if has_ctrl
        z_tip_m2 = 1.46 * quat_z_body_in_orb(ctrl.q);
    else
        z_tip_m2 = z_tip_m1;
    end

    % Decimated indices for crisp, fast bottom telemetry strip plots
    tele_idx       = unique([1:50:num_pts, num_pts]);
    t_tele         = t(tele_idx);
    err_mekf_tele  = max(1e-3, mekf.err_att_deg(tele_idx));
    bm_hat_tele    = mekf.bm_hat(:, tele_idx);
    ecl_intervals  = find_eclipse_intervals(t, env.in_eclipse);

    if has_ctrl
        w_ctrl_tele   = ctrl.w_norm_deg_s(tele_idx);
        err_ctrl_tele = max(1e-3, ctrl.pointing_err_deg(tele_idx));
        w_ctrl_ymax   = max(7.0, 1.12 * max(ctrl.w_norm_deg_s));
    else
        w_ctrl_tele   = zeros(size(t_tele));
        err_ctrl_tele = ones(size(t_tele));
        w_ctrl_ymax   = 7.0;
    end

    %% 3. Aerospace Deep-Space Theme Palette & Fixed Widescreen Figure
    col_bg      = [0.04, 0.06, 0.11];
    col_panel   = [0.06, 0.09, 0.16];
    col_hud     = [0.07, 0.11, 0.19];
    col_border  = [0.20, 0.36, 0.56];
    col_txt     = [0.92, 0.96, 1.00];
    col_subtxt  = [0.68, 0.80, 0.94];
    col_cyan    = [0.12, 0.88, 1.00];
    col_gold    = [1.00, 0.80, 0.16];
    col_emerald = [0.12, 0.94, 0.62];
    col_orange  = [1.00, 0.56, 0.14];
    col_magenta = [0.98, 0.28, 0.84];
    col_grid    = [0.28, 0.40, 0.58];

    vis_mode = 'off';
    if open_window && ~export_media
        vis_mode = 'on';
    end

    fig = figure('Name', 'CubeSat 1U ADCS — 3D Mission Control Simulator', ...
                 'NumberTitle', 'off', ...
                 'Color', col_bg, ...
                 'Units', 'pixels', ...
                 'Position', [50, 40, 1440, 780], ...
                 'Resize', 'off', ...
                 'InvertHardcopy', 'off', ...
                 'Visible', vis_mode);

    %% 4. Top Mission-Control HUD Banner & Export Footer Bar
    annotation(fig, 'rectangle', [0.01, 0.935, 0.98, 0.055], ...
        'FaceColor', col_hud, ...
        'EdgeColor', col_border, ...
        'LineWidth', 1.1);

    annotation(fig, 'textbox', [0.018, 0.937, 0.46, 0.050], ...
        'String', 'CUBESAT 1U ADCS  |  3D MISSION CONTROL SIMULATOR', ...
        'EdgeColor', 'none', ...
        'HorizontalAlignment', 'left', ...
        'VerticalAlignment', 'middle', ...
        'FontSize', 12.5, ...
        'FontWeight', 'bold', ...
        'Color', col_txt);

    h_hud = annotation(fig, 'textbox', [0.47, 0.937, 0.512, 0.050], ...
        'String', '', ...
        'EdgeColor', 'none', ...
        'HorizontalAlignment', 'right', ...
        'VerticalAlignment', 'middle', ...
        'FontSize', 10.2, ...
        'FontWeight', 'bold', ...
        'Color', col_cyan);

    footer_str = sprintf(['1U CubeSat (J = [%.1f, %.1f, %.1f] mkg\\cdotm^2)   |   ', ...
        'LEO h = %.0f km, i = %.1f^\\circ   |   IGRF-13 + Cylindrical Umbra   |   ', ...
        '9-State MEKF & Closed-Loop B-Dot / RW Nadir Control'], ...
        cfg.base.Jx*1e3, cfg.base.Jy*1e3, cfg.base.Jz*1e3, ...
        cfg.base.alt_km, cfg.base.inc_deg);
    h_footer = annotation(fig, 'textbox', [0.01, 0.010, 0.98, 0.044], ...
        'String', footer_str, ...
        'BackgroundColor', col_hud, ...
        'EdgeColor', col_border, ...
        'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'middle', ...
        'FontSize', 8.8, ...
        'Color', col_subtxt, ...
        'LineWidth', 0.9);

    %% 5. LEFT 3D PANEL: Orbit-Frame 1U CubeSat Attitude
    axL = axes(fig, 'Units', 'normalized', ...
               'OuterPosition', [0.01, 0.255, 0.475, 0.672], ...
               'PositionConstraint', 'outerposition', ...
               'Color', col_bg, ...
               'XColor', col_subtxt, ...
               'YColor', col_subtxt, ...
               'ZColor', col_subtxt, ...
               'GridColor', col_grid, ...
               'GridAlpha', 0.24, ...
               'Box', 'on', ...
               'FontSize', 8.8);
    hold(axL, 'on');

    limL = 2.40;

    % Distant 3D Starfield (skybox inside [-0.98*limL, 0.98*limL]^3)
    [starsL_dim, starsL_bri] = build_skybox_stars(limL, 230, 70, 20261);
    plot3(axL, starsL_dim(:, 1), starsL_dim(:, 2), starsL_dim(:, 3), '.', ...
        'Color', [0.46, 0.56, 0.72], 'MarkerSize', 2.4, 'HandleVisibility', 'off');
    plot3(axL, starsL_bri(:, 1), starsL_bri(:, 2), starsL_bri(:, 3), '.', ...
        'Color', [0.85, 0.92, 1.00], 'MarkerSize', 4.0, 'HandleVisibility', 'off');

    % Orbit Reference Frame dashed triad (X_o Vel, Y_o -Norm, Z_o Nadir)
    col_orb = [0.54, 0.64, 0.78];
    col_neg = [0.24, 0.31, 0.44];
    plot3(axL, [-1.15, 0], [0, 0], [0, 0], ':', 'Color', col_neg, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    plot3(axL, [0, 0], [-1.15, 0], [0, 0], ':', 'Color', col_neg, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    plot3(axL, [0, 0], [0, 0], [-1.15, 0], ':', 'Color', col_neg, 'LineWidth', 0.9, 'HandleVisibility', 'off');
    plot3(axL, [0, 2.08], [0, 0], [0, 0], '--', 'Color', col_orb, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    plot3(axL, [0, 0], [0, 2.08], [0, 0], '--', 'Color', col_orb, 'LineWidth', 1.1, 'HandleVisibility', 'off');
    plot3(axL, [0, 0], [0, 0], [0, 2.08], '--', 'Color', col_orb, 'LineWidth', 1.1, 'HandleVisibility', 'off');

    text(axL, 2.16, 0, 0, 'X_o (Vel)',   'Color', col_orb, 'FontSize', 8.4, 'FontWeight', 'bold');
    text(axL, 0, 2.16, 0, 'Y_o (-Norm)', 'Color', col_orb, 'FontSize', 8.4, 'FontWeight', 'bold');
    text(axL, 0, 0, 2.16, 'Z_o (Nadir)', 'Color', col_orb, 'FontSize', 8.4, 'FontWeight', 'bold');

    % Build High-Detail 1U CubeSat Geometry in Body Frame
    % Passive DCM convention: v_B = A(q)*v_O  ==>  p_O = A(q)'*p_B  ==>  V_O = V_B * A(q)
    geom = build_cubesat_geometry();

    k0      = 1;
    A_true0 = quat2dcm_passive(p2.q(:, k0));
    A_est0  = quat2dcm_passive(mekf.q_hat(:, k0));

    % Dark structural CubeSat core
    h_chassis = patch(axL, ...
        'Vertices', geom.V_chassis * A_true0, ...
        'Faces',    geom.F_chassis, ...
        'FaceColor', [0.16, 0.22, 0.31], ...
        'EdgeColor', [0.08, 0.12, 0.18], ...
        'LineWidth', 0.8, ...
        'FaceAlpha', 0.97, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.50, ...
        'DiffuseStrength', 0.72, ...
        'SpecularStrength', 0.55, ...
        'DisplayName', '1U CubeSat (True)');

    % Brushed silver aluminum corner rails & frame
    h_rails = patch(axL, ...
        'Vertices', geom.V_rails * A_true0, ...
        'Faces',    geom.F_rails, ...
        'FaceColor', [0.76, 0.82, 0.89], ...
        'EdgeColor', [0.38, 0.44, 0.52], ...
        'LineWidth', 0.55, ...
        'FaceAlpha', 0.98, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.55, ...
        'DiffuseStrength', 0.70, ...
        'SpecularStrength', 0.85, ...
        'HandleVisibility', 'off');

    % Gold MLI thermal blanket panels, wing hinges & trim
    h_mli = patch(axL, ...
        'Vertices', geom.V_mli * A_true0, ...
        'Faces',    geom.F_mli, ...
        'FaceColor', [0.94, 0.74, 0.18], ...
        'EdgeColor', [0.55, 0.40, 0.06], ...
        'LineWidth', 0.65, ...
        'FaceAlpha', 0.98, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.52, ...
        'DiffuseStrength', 0.78, ...
        'SpecularStrength', 0.90, ...
        'HandleVisibility', 'off');

    % Deep navy photovoltaic solar wings (+/- Y_B)
    h_wings = patch(axL, ...
        'Vertices', geom.V_wings * A_true0, ...
        'Faces',    geom.F_wings, ...
        'FaceColor', [0.08, 0.18, 0.44], ...
        'EdgeColor', [0.78, 0.64, 0.20], ...
        'LineWidth', 0.95, ...
        'FaceAlpha', 0.97, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.55, ...
        'DiffuseStrength', 0.75, ...
        'SpecularStrength', 0.82, ...
        'HandleVisibility', 'off');

    % Fine silver photovoltaic cell gridlines
    V_grid0 = geom.V_wing_grid * A_true0;
    h_wgrid = plot3(axL, V_grid0(:, 1), V_grid0(:, 2), V_grid0(:, 3), '-', ...
        'Color', [0.76, 0.85, 0.96], 'LineWidth', 0.65, 'HandleVisibility', 'off');

    % Nadir optical telescope barrel (+Z_B) + sapphire lens + translucent cyan FOV cone
    h_barrel = patch(axL, ...
        'Vertices', geom.V_barrel * A_true0, ...
        'Faces',    geom.F_barrel, ...
        'FaceColor', [0.24, 0.29, 0.37], ...
        'EdgeColor', [0.10, 0.14, 0.20], ...
        'LineWidth', 0.6, ...
        'FaceAlpha', 0.96, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.48, ...
        'DiffuseStrength', 0.70, ...
        'SpecularStrength', 0.75, ...
        'HandleVisibility', 'off');

    h_lens = patch(axL, ...
        'Vertices', geom.V_lens * A_true0, ...
        'Faces',    geom.F_lens, ...
        'FaceColor', [0.12, 0.76, 0.94], ...
        'EdgeColor', [0.60, 0.92, 1.00], ...
        'LineWidth', 0.75, ...
        'FaceAlpha', 0.94, ...
        'HandleVisibility', 'off');

    h_fov = patch(axL, ...
        'Vertices', geom.V_fov * A_true0, ...
        'Faces',    geom.F_fov, ...
        'FaceColor', [0.06, 0.88, 1.00], ...
        'EdgeColor', [0.22, 0.92, 1.00], ...
        'FaceAlpha', 0.13, ...
        'EdgeAlpha', 0.22, ...
        'LineWidth', 0.55, ...
        'FaceLighting', 'none', ...
        'DisplayName', 'Nadir Optical FOV');

    % 3 Miniature Reaction Wheel discs (copper/steel rim accents on -Z_B deck)
    h_rws = patch(axL, ...
        'Vertices', geom.V_rws * A_true0, ...
        'Faces',    geom.F_rws, ...
        'FaceColor', [0.84, 0.50, 0.24], ...
        'EdgeColor', [0.42, 0.24, 0.10], ...
        'LineWidth', 0.45, ...
        'FaceAlpha', 0.96, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.52, ...
        'DiffuseStrength', 0.75, ...
        'SpecularStrength', 0.85, ...
        'HandleVisibility', 'off');

    % Digital Sun Sensor gold bezel + silicon aperture on +X_B face
    h_dss_bezel = patch(axL, ...
        'Vertices', geom.V_dss_bezel * A_true0, ...
        'Faces',    geom.F_dss_bezel, ...
        'FaceColor', [0.98, 0.80, 0.20], ...
        'EdgeColor', [0.55, 0.40, 0.05], ...
        'LineWidth', 0.6, ...
        'FaceAlpha', 0.98, ...
        'HandleVisibility', 'off');

    h_dss_glass = patch(axL, ...
        'Vertices', geom.V_dss_glass * A_true0, ...
        'Faces',    geom.F_dss_glass, ...
        'FaceColor', [0.08, 0.16, 0.28], ...
        'EdgeColor', [0.45, 0.78, 0.96], ...
        'LineWidth', 0.6, ...
        'FaceAlpha', 0.96, ...
        'HandleVisibility', 'off');

    % UHF Dipole Whip Antennas (4 metallic rods from -Z_B corners)
    V_ant0 = geom.V_ant * A_true0;
    h_ant = plot3(axL, V_ant0(:, 1), V_ant0(:, 2), V_ant0(:, 3), '-', ...
        'Color', [0.84, 0.90, 0.96], 'LineWidth', 1.25, 'HandleVisibility', 'off');

    % Luminous RGB Body-Frame Axes (X_B red, Y_B green, Z_B cyan)
    xb0 = 1.32 * A_true0(1, :);
    yb0 = 1.82 * A_true0(2, :);
    zb0 = 1.56 * A_true0(3, :);
    h_xb = plot3(axL, [0, xb0(1)], [0, xb0(2)], [0, xb0(3)], '-', 'Color', [1.00, 0.36, 0.36], 'LineWidth', 1.8, 'HandleVisibility', 'off');
    h_yb = plot3(axL, [0, yb0(1)], [0, yb0(2)], [0, yb0(3)], '-', 'Color', [0.32, 0.96, 0.48], 'LineWidth', 1.8, 'HandleVisibility', 'off');
    h_zb = plot3(axL, [0, zb0(1)], [0, zb0(2)], [0, zb0(3)], '-', 'Color', [0.30, 0.80, 1.00], 'LineWidth', 1.8, 'HandleVisibility', 'off');
    h_xb_lbl = text(axL, 1.10*xb0(1), 1.10*xb0(2), 1.10*xb0(3), 'X_B', 'Color', [1.00, 0.48, 0.48], 'FontSize', 8.0, 'FontWeight', 'bold');
    h_yb_lbl = text(axL, 1.08*yb0(1), 1.08*yb0(2), 1.08*yb0(3), 'Y_B', 'Color', [0.42, 0.98, 0.56], 'FontSize', 8.0, 'FontWeight', 'bold');
    h_zb_lbl = text(axL, 1.08*zb0(1), 1.08*zb0(2), 1.08*zb0(3), 'Z_B', 'Color', [0.46, 0.86, 1.00], 'FontSize', 8.0, 'FontWeight', 'bold');

    % Fading 3D Tip-Trajectory Ribbon of Body +Z_B boresight (3 fading segments)
    h_trail1 = plot3(axL, nan, nan, nan, '-', 'Color', [0.14, 0.62, 0.80, 0.28], 'LineWidth', 1.2, 'HandleVisibility', 'off');
    h_trail2 = plot3(axL, nan, nan, nan, '-', 'Color', [0.22, 0.82, 0.96, 0.58], 'LineWidth', 1.8, 'HandleVisibility', 'off');
    h_trail3 = plot3(axL, nan, nan, nan, '-', 'Color', [0.58, 0.96, 1.00, 0.94], 'LineWidth', 2.4, 'DisplayName', '+Z_B Boresight Trail');

    % Mode 1 Overlay: Translucent Emerald MEKF Estimated Wireframe
    h_est_box = patch(axL, ...
        'Vertices', geom.V_est_box * A_est0, ...
        'Faces',    geom.F_chassis, ...
        'FaceColor', col_emerald, ...
        'FaceAlpha', 0.08, ...
        'EdgeColor', col_emerald, ...
        'LineWidth', 1.55, ...
        'LineStyle', '--', ...
        'FaceLighting', 'none', ...
        'DisplayName', 'MEKF Estimate');

    h_est_wings = patch(axL, ...
        'Vertices', geom.V_est_wings * A_est0, ...
        'Faces',    geom.F_est_wings, ...
        'FaceColor', col_emerald, ...
        'FaceAlpha', 0.05, ...
        'EdgeColor', col_emerald, ...
        'LineWidth', 1.25, ...
        'LineStyle', '--', ...
        'FaceLighting', 'none', ...
        'HandleVisibility', 'off');

    % Mode 2 Overlay: Fixed Target Nadir Reference Wireframe (A = I)
    h_tgt_box = patch(axL, ...
        'Vertices', geom.V_est_box, ...
        'Faces',    geom.F_chassis, ...
        'FaceColor', col_cyan, ...
        'FaceAlpha', 0.05, ...
        'EdgeColor', col_cyan, ...
        'LineWidth', 1.4, ...
        'LineStyle', '--', ...
        'FaceLighting', 'none', ...
        'Visible', 'off', ...
        'DisplayName', 'Target Nadir Ref');

    h_tgt_wings = patch(axL, ...
        'Vertices', geom.V_est_wings, ...
        'Faces',    geom.F_est_wings, ...
        'FaceColor', col_cyan, ...
        'FaceAlpha', 0.03, ...
        'EdgeColor', col_cyan, ...
        'LineWidth', 1.15, ...
        'LineStyle', '--', ...
        'FaceLighting', 'none', ...
        'Visible', 'off', ...
        'HandleVisibility', 'off');

    % Live 3D Vectors in Orbit Frame: Earth B_orb (cyan) & Sun (gold)
    b_o0 = p4.H_o(:, k0);
    s_o0 = env.sun_orb(:, k0);

    h_bvec = quiver3(axL, 0, 0, 0, 1.82*b_o0(1), 1.82*b_o0(2), 1.82*b_o0(3), ...
        'AutoScale', 'off', 'Color', col_cyan, 'LineWidth', 2.3, ...
        'MaxHeadSize', 0.35, 'DisplayName', 'Earth B_{orb} Vector');
    h_blbl = text(axL, 1.98*b_o0(1), 1.98*b_o0(2), 1.98*b_o0(3), 'B_{orb}', ...
        'Color', [0.35, 0.92, 1.00], 'FontWeight', 'bold', 'FontSize', 8.8);

    h_svec = quiver3(axL, 0, 0, 0, 1.92*s_o0(1), 1.92*s_o0(2), 1.92*s_o0(3), ...
        'AutoScale', 'off', 'Color', col_gold, 'LineWidth', 2.5, ...
        'MaxHeadSize', 0.35, 'DisplayName', 'Sun Vector');
    h_slbl = text(axL, 2.08*s_o0(1), 2.08*s_o0(2), 2.08*s_o0(3), 'Sun', ...
        'Color', col_gold, 'FontWeight', 'bold', 'FontSize', 8.8);

    % Mode 2 Live Vectors in Orbit Frame: Angular Velocity w_bi (orange) & MTQ Dipole m_mtq (magenta)
    h_wvec = quiver3(axL, 0, 0, 0, 0.1, 0, 0, ...
        'AutoScale', 'off', 'Color', col_orange, 'LineWidth', 2.5, ...
        'MaxHeadSize', 0.38, 'Visible', 'off', 'DisplayName', '\omega_{bi} Spin Vector');
    h_wlbl = text(axL, 0.1, 0, 0, '\omega_{bi}', ...
        'Color', col_orange, 'FontWeight', 'bold', 'FontSize', 8.8, 'Visible', 'off');

    h_mvec = quiver3(axL, 0, 0, 0, 0, 0.1, 0, ...
        'AutoScale', 'off', 'Color', col_magenta, 'LineWidth', 2.4, ...
        'MaxHeadSize', 0.38, 'Visible', 'off', 'DisplayName', 'm_{MTQ} Dipole');
    h_mlbl = text(axL, 0, 0.1, 0, 'm_{MTQ}', ...
        'Color', col_magenta, 'FontWeight', 'bold', 'FontSize', 8.8, 'Visible', 'off');

    % Figure-level status badges on Left Panel (sleek pills in upper margins, immune to 3D clipping)
    h_ecl_badge = annotation(fig, 'textbox', [0.022, 0.858, 0.158, 0.025], ...
        'String', 'ECLIPSE — SUN SENSOR BLIND', ...
        'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'middle', ...
        'Color', 'w', ...
        'BackgroundColor', [0.80, 0.10, 0.14], ...
        'EdgeColor', [1.00, 0.45, 0.45], ...
        'FontWeight', 'bold', ...
        'FontSize', 8.0, ...
        'Margin', 2, ...
        'LineWidth', 1.0, ...
        'Visible', 'off');

    h_phase_badge = annotation(fig, 'textbox', [0.315, 0.858, 0.158, 0.025], ...
        'String', 'PHASE A: B-DOT DETUMBLING', ...
        'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'middle', ...
        'Color', 'w', ...
        'BackgroundColor', [0.84, 0.48, 0.06], ...
        'EdgeColor', [1.00, 0.80, 0.35], ...
        'FontWeight', 'bold', ...
        'FontSize', 8.0, ...
        'Margin', 2, ...
        'LineWidth', 1.0, ...
        'Visible', 'off');

    hold(axL, 'off');
    xlim(axL, [-limL, limL]);
    ylim(axL, [-limL, limL]);
    zlim(axL, [-limL, limL]);
    daspect(axL, [1, 1, 1]);
    pbaspect(axL, [1, 1, 1]);
    view(axL, 38, 24);
    grid(axL, 'on');
    xlabel(axL, 'X_o [-]', 'Color', col_subtxt, 'FontSize', 8.8);
    ylabel(axL, 'Y_o [-]', 'Color', col_subtxt, 'FontSize', 8.8);
    zlabel(axL, 'Z_o (Nadir) [-]', 'Color', col_subtxt, 'FontSize', 8.8);

    % Dual-key aerospace lighting for metallic 3D shading
    light(axL, 'Position', [4.5, 3.2, 4.0], 'Style', 'infinite', 'Color', [1.00, 0.98, 0.94]);
    light(axL, 'Position', [-4.0, -3.5, -2.5], 'Style', 'infinite', 'Color', [0.38, 0.52, 0.76]);

    h_titleL = title(axL, {'Orbit Frame 1U CubeSat Attitude'; ' '}, ...
        'Color', col_txt, 'FontSize', 9.4, 'FontWeight', 'bold');

    legL = legend(axL, [h_chassis, h_est_box, h_fov, h_bvec, h_svec, h_trail3], ...
        {'1U CubeSat (True)', 'MEKF Estimate', 'Nadir Optical FOV', ...
         'Earth B_{orb}', 'Sun Vector', '+Z_B Trail'}, ...
        'Location', 'southwest', 'FontSize', 7.5, ...
        'Color', col_panel, 'EdgeColor', col_border, 'TextColor', col_txt);
    legL.AutoUpdate = 'off';

    %% 6. RIGHT 3D PANEL: Rotating Textured 3D Earth, Dipole Field & Umbra Shadow
    axR = axes(fig, 'Units', 'normalized', ...
               'OuterPosition', [0.500, 0.255, 0.490, 0.672], ...
               'PositionConstraint', 'outerposition', ...
               'Color', col_bg, ...
               'XColor', col_subtxt, ...
               'YColor', col_subtxt, ...
               'ZColor', col_subtxt, ...
               'GridColor', col_grid, ...
               'GridAlpha', 0.22, ...
               'Box', 'on', ...
               'FontSize', 8.8);
    hold(axR, 'on');

    limR = 2.28 * R_E; % ~14,542 km -> fits Earth, orbit, L=1.85 dipoles & -2.1 R_E umbra

    % Distant 3D Starfield (skybox inside [-0.98*limR, 0.98*limR]^3, radii 14,250..24,680 km)
    [starsR_dim, starsR_bri] = build_skybox_stars(limR, 230, 70, 20262);
    plot3(axR, starsR_dim(:, 1), starsR_dim(:, 2), starsR_dim(:, 3), '.', ...
        'Color', [0.46, 0.56, 0.72], 'MarkerSize', 2.4, 'HandleVisibility', 'off');
    plot3(axR, starsR_bri(:, 1), starsR_bri(:, 2), starsR_bri(:, 3), '.', ...
        'Color', [0.85, 0.92, 1.00], 'MarkerSize', 4.0, 'HandleVisibility', 'off');

    % Photorealistic Textured 3D Earth Mesh (60x120 grid, ECEF base + RGB albedo)
    earth = build_earth_mesh(60, 120);
    cg0   = cos(gmst_vec(k0));
    sg0   = sin(gmst_vec(k0));
    nx0   =  cg0 * earth.xe - sg0 * earth.ye;
    ny0   =  sg0 * earth.xe + cg0 * earth.ye;
    nz0   =  earth.ze;
    C_e0  = shade_earth_rgb(earth.albedo, nx0, ny0, nz0, s_eci);

    h_earth = surf(axR, R_E * nx0, R_E * ny0, R_E * nz0, C_e0, ...
        'EdgeColor', 'none', ...
        'FaceColor', 'interp', ...
        'FaceLighting', 'none', ...
        'HandleVisibility', 'off');

    % Translucent sky-blue atmospheric glow shell (1.035 * R_E)
    [xa, ya, za] = sphere(40);
    surf(axR, 1.035 * R_E * xa, 1.035 * R_E * ya, 1.035 * R_E * za, ...
        'FaceColor', [0.24, 0.68, 1.00], ...
        'FaceAlpha', 0.08, ...
        'EdgeColor', 'none', ...
        'FaceLighting', 'none', ...
        'HandleVisibility', 'off');

    % 3D Tilted Geomagnetic Dipole Field Lines (8 shells, L = 1.85, tilt 11.7 deg)
    dip = build_dipole_lines(R_E, 1.85, cfg.base.eps_rad, 8);
    xd0 = cg0 * dip.x - sg0 * dip.y;
    yd0 = sg0 * dip.x + cg0 * dip.y;
    h_dipole = plot3(axR, xd0, yd0, dip.z, '-', ...
        'Color', [0.20, 0.85, 1.00, 0.42], ...
        'LineWidth', 1.15, ...
        'DisplayName', 'Dipole Field (L = 1.85)');

    % 3D Earth Umbra Shadow Cylinder (terminator plane to -2.1 * R_E * s_eci)
    umb = build_umbra_cylinder(R_E, s_eci, 2.10);
    h_umbra = surf(axR, umb.X, umb.Y, umb.Z, ...
        'FaceColor', [0.12, 0.22, 0.52], ...
        'FaceAlpha', 0.24, ...
        'EdgeColor', 'none', ...
        'FaceLighting', 'none', ...
        'DisplayName', 'Earth Umbra Shadow');
    plot3(axR, umb.rays_x, umb.rays_y, umb.rays_z, ':', ...
        'Color', [0.26, 0.42, 0.72, 0.45], 'LineWidth', 0.85, 'HandleVisibility', 'off');
    plot3(axR, umb.ring_x, umb.ring_y, umb.ring_z, '--', ...
        'Color', [0.30, 0.48, 0.80, 0.50], 'LineWidth', 0.90, 'HandleVisibility', 'off');

    % 3D LEO Orbit Ring: Glowing Gold (Sunlit) vs Deep Indigo (Eclipse)
    orb_idx = unique([1:35:num_pts, num_pts]);
    r_orb   = env.r_eci(:, orb_idx) / 1000;
    r_sun   = r_orb; r_sun(:, env.in_eclipse(orb_idx))  = NaN;
    r_ecl   = r_orb; r_ecl(:, env.in_sunlight(orb_idx)) = NaN;

    h_orb_sun = plot3(axR, r_sun(1, :), r_sun(2, :), r_sun(3, :), '-', ...
        'Color', col_gold, 'LineWidth', 2.6, 'DisplayName', 'LEO Orbit (Sunlit)');
    h_orb_ecl = plot3(axR, r_ecl(1, :), r_ecl(2, :), r_ecl(3, :), '-', ...
        'Color', [0.28, 0.44, 0.96], 'LineWidth', 2.8, 'DisplayName', 'LEO Orbit (Eclipse)');

    % Earth-to-Sun Golden Direction Arrow
    p_sun0 = 1.15 * R_E * s_eci;
    d_sun  = 0.62 * R_E * s_eci;
    quiver3(axR, p_sun0(1), p_sun0(2), p_sun0(3), d_sun(1), d_sun(2), d_sun(3), ...
        'AutoScale', 'off', 'Color', col_gold, 'LineWidth', 2.8, ...
        'MaxHeadSize', 0.45, 'HandleVisibility', 'off');
    p_sun_lbl = 1.90 * R_E * s_eci;
    text(axR, p_sun_lbl(1), p_sun_lbl(2), p_sun_lbl(3), 'To Sun', ...
        'Color', col_gold, 'FontWeight', 'bold', 'FontSize', 9.2, ...
        'HorizontalAlignment', 'center');

    % Moving CubeSat Marker, Live Nadir Beam & Glowing Cyan Ground Footprint Circle
    r_k0  = env.r_eci(:, k0) / 1000;
    u_r0  = r_k0 / norm(r_k0);
    p_sub = 1.008 * R_E * u_r0;
    [fp_ring0, fp_coneV0, fp_coneF] = compute_footprint(r_k0, u_r0, R_E, deg2rad(7.0), 24);

    h_fp_cone = patch(axR, ...
        'Vertices', fp_coneV0, ...
        'Faces',    fp_coneF, ...
        'FaceColor', col_cyan, ...
        'FaceAlpha', 0.22, ...
        'EdgeColor', 'none', ...
        'FaceLighting', 'none', ...
        'HandleVisibility', 'off');
    h_fp_ring = plot3(axR, fp_ring0(1, :), fp_ring0(2, :), fp_ring0(3, :), '-', ...
        'Color', [0.30, 0.96, 1.00], 'LineWidth', 1.7, 'HandleVisibility', 'off');
    h_nadir = plot3(axR, [p_sub(1), r_k0(1)], [p_sub(2), r_k0(2)], [p_sub(3), r_k0(3)], '-', ...
        'Color', col_cyan, 'LineWidth', 1.6, 'HandleVisibility', 'off');
    h_sat = plot3(axR, r_k0(1), r_k0(2), r_k0(3), 'o', ...
        'MarkerSize', 9.5, 'MarkerFaceColor', [1.00, 0.34, 0.16], ...
        'MarkerEdgeColor', col_gold, 'LineWidth', 1.6, 'DisplayName', '1U CubeSat & Swath');

    hold(axR, 'off');
    xlim(axR, [-limR, limR]);
    ylim(axR, [-limR, limR]);
    zlim(axR, [-limR, limR]);
    daspect(axR, [1, 1, 1]);
    pbaspect(axR, [1, 1, 1]);
    view(axR, 38, 22);
    grid(axR, 'on');
    xlabel(axR, 'X_{ECI} [km]', 'Color', col_subtxt, 'FontSize', 8.8);
    ylabel(axR, 'Y_{ECI} [km]', 'Color', col_subtxt, 'FontSize', 8.8);
    zlabel(axR, 'Z_{ECI} [km]', 'Color', col_subtxt, 'FontSize', 8.8);

    h_titleR = title(axR, {'Rotating 3D Earth & LEO Orbit (ECI)'; ' '}, ...
        'Color', col_txt, 'FontSize', 9.4, 'FontWeight', 'bold');

    legR = legend(axR, [h_orb_sun, h_orb_ecl, h_dipole, h_umbra, h_sat], ...
        {'LEO Orbit (Sunlit)', 'LEO Orbit (Eclipse)', 'Dipole Field (L=1.85)', ...
         'Earth Umbra Shadow', '1U CubeSat & Swath'}, ...
        'Location', 'southwest', 'FontSize', 7.5, ...
        'Color', col_panel, 'EdgeColor', col_border, 'TextColor', col_txt);
    legR.AutoUpdate = 'off';

    %% 7. BOTTOM TELEMETRY STRIP (Synchronized Scrolling Plots + Live Cursors)
    axBL = axes(fig, 'Units', 'normalized', ...
                'Position', [0.055, 0.112, 0.415, 0.118], ...
                'Color', col_panel, ...
                'XColor', col_subtxt, ...
                'YColor', col_subtxt, ...
                'GridColor', col_grid, ...
                'GridAlpha', 0.32, ...
                'Box', 'on', ...
                'FontSize', 8.2);
    hold(axBL, 'on');
    grid(axBL, 'on');
    xlim(axBL, [t(1), t(end)]);
    xlabel(axBL, 'Mission Time [s]', 'Color', col_subtxt, 'FontSize', 8.4);

    axBR = axes(fig, 'Units', 'normalized', ...
                'Position', [0.545, 0.112, 0.425, 0.118], ...
                'Color', col_panel, ...
                'XColor', col_subtxt, ...
                'YColor', col_subtxt, ...
                'GridColor', col_grid, ...
                'GridAlpha', 0.32, ...
                'Box', 'on', ...
                'FontSize', 8.2);
    hold(axBR, 'on');
    grid(axBR, 'on');
    xlim(axBR, [t(1), t(end)]);
    xlabel(axBR, 'Mission Time [s]', 'Color', col_subtxt, 'FontSize', 8.4);

    % Handles updated when switching Mode 1 <-> Mode 2 on bottom telemetry strip
    h_curBL = gobjects(0);
    h_dotBL = gobjects(0);
    h_curBR = gobjects(0);
    h_dotBR = gobjects(0);

    %% 8. Interactive State & Initial Render
    state.mode        = 1;
    state.k           = 1;
    state.is_playing  = false;
    state.speed_steps = [150, 300, 750, 1500]; % samples per tick (15, 30, 75, 150 s)
    state.speed_idx   = 2;                     % default 2x

    play_timer = [];
    h_btn_play = [];
    h_sld_time = [];
    h_txt_time = [];

    % Realize auto-fitted 3D layout BEFORE calling axis('vis3d') (R2022b rule)
    apply_mode_visuals(1);
    update_frame(1, false);
    drawnow;
    axis(axL, 'vis3d');
    axis(axR, 'vis3d');

    %% 9. Media Export Pipeline (120-Frame GIF + 24-FPS Dual-Mode MP4 + 2 PNGs)
    num_mp4_written = 0;
    actual_mp4_path = mp4_path;

    if export_media
        % Open MP4 VideoWriter (with Motion JPEG AVI fallback if MPEG-4 unavailable)
        try
            vw = VideoWriter(mp4_path, 'MPEG-4');
            vw.FrameRate = 24;
            vw.Quality   = 92;
            open(vw);
        catch
            try
                actual_mp4_path = fullfile(cfg.adcs_fig_dir, 'adcs_3d_mission.avi');
                vw = VideoWriter(actual_mp4_path, 'Motion JPEG AVI');
                vw.FrameRate = 24;
                vw.Quality   = 92;
                open(vw);
            catch
                vw = [];
                actual_mp4_path = '';
            end
        end
        vw_guard = onCleanup(@() close_video_safe(vw));

        H0 = 0;
        W0 = 0;
        bg_u8 = uint8(round(col_bg * 255));

        % --- PASS 1: Mode 1 Full Orbit (GIF + MP4 Part 1 + Sunlit Snapshot) ---
        apply_mode_visuals(1);
        for fi = 1:num_gif
            k = frame_idx_m1(fi);
            update_frame(k, false);
            drawnow;

            frame = getframe(fig);
            im    = downsample_if_retina(frame2im(frame));
            if fi == 1
                [H_raw, W_raw, ~] = size(im);
                H0 = 2 * floor(H_raw / 2);
                W0 = 2 * floor(W_raw / 2);
            end
            im = match_frame_size(im, H0, W0, bg_u8);

            [imind, cm] = rgb2ind(im, 256);
            if fi == 1
                imwrite(imind, cm, gif_path, 'gif', 'Loopcount', inf, 'DelayTime', 0.06);
            else
                imwrite(imind, cm, gif_path, 'gif', 'WriteMode', 'append', 'DelayTime', 0.06);
            end

            if ~isempty(vw)
                writeVideo(vw, im);
                num_mp4_written = num_mp4_written + 1;
            end

            if fi == snap_m1_fi
                exportgraphics(fig, snapshot_path, 'Resolution', 200, 'BackgroundColor', col_bg);
            end
            if ~has_ctrl && fi == snap_m2_fi
                exportgraphics(fig, snapshot_ctrl_path, 'Resolution', 200, 'BackgroundColor', col_bg);
            end
        end

        % --- PASS 2: Mode 2 Active Control (MP4 Part 2 + Control/Eclipse Snapshot) ---
        if has_ctrl
            apply_mode_visuals(2);
            num_m2 = numel(frame_idx_m2);
            for fi = 1:num_m2
                k = frame_idx_m2(fi);
                update_frame(k, false);
                drawnow;

                if ~isempty(vw)
                    frame = getframe(fig);
                    im    = match_frame_size(downsample_if_retina(frame2im(frame)), H0, W0, bg_u8);
                    writeVideo(vw, im);
                    num_mp4_written = num_mp4_written + 1;
                end

                if fi == snap_m2_fi
                    exportgraphics(fig, snapshot_ctrl_path, 'Resolution', 200, 'BackgroundColor', col_bg);
                end
            end
            % Return to Mode 1 sunlit converged frame for interactive window startup
            apply_mode_visuals(1);
            update_frame(frame_idx_m1(snap_m1_fi), false);
        end

        delete(vw_guard);
    else
        % Interactive-only launch: open cleanly on Mode 1 converged sunlit frame
        apply_mode_visuals(1);
        update_frame(frame_idx_m1(snap_m1_fi), false);
    end

    %% 10. Interactive Control Bar (Created AFTER Export when open_window == true)
    if open_window
        set(h_footer, 'Visible', 'off');

        h_bar = uipanel(fig, ...
            'Units', 'normalized', ...
            'Position', [0.01, 0.008, 0.98, 0.054], ...
            'BackgroundColor', col_hud, ...
            'ForegroundColor', col_txt, ...
            'HighlightColor', col_border, ...
            'BorderType', 'line', ...
            'Tag', 'panel_controls');

        h_btn_play = uicontrol(h_bar, ...
            'Style', 'pushbutton', ...
            'String', 'Play', ...
            'Units', 'normalized', ...
            'Position', [0.008, 0.16, 0.078, 0.68], ...
            'BackgroundColor', [0.10, 0.42, 0.64], ...
            'ForegroundColor', 'w', ...
            'FontWeight', 'bold', ...
            'FontSize', 9.2, ...
            'Tag', 'btn_play', ...
            'Callback', @on_play_pause);

        h_sld_time = uicontrol(h_bar, ...
            'Style', 'slider', ...
            'Min', t(1), ...
            'Max', t(end), ...
            'Value', t(state.k), ...
            'SliderStep', [1/120, 1/12], ...
            'Units', 'normalized', ...
            'Position', [0.094, 0.22, 0.285, 0.56], ...
            'BackgroundColor', [0.16, 0.24, 0.38], ...
            'Tag', 'sld_time', ...
            'Callback', @on_slider_change);

        h_txt_time = uicontrol(h_bar, ...
            'Style', 'text', ...
            'String', sprintf('t = %4.0f / %.0f s', t(state.k), t(end)), ...
            'Units', 'normalized', ...
            'Position', [0.384, 0.16, 0.112, 0.64], ...
            'BackgroundColor', col_hud, ...
            'ForegroundColor', col_cyan, ...
            'FontWeight', 'bold', ...
            'FontSize', 9.0, ...
            'HorizontalAlignment', 'center', ...
            'Tag', 'txt_time');

        uicontrol(h_bar, ...
            'Style', 'text', ...
            'String', 'Speed:', ...
            'Units', 'normalized', ...
            'Position', [0.500, 0.16, 0.042, 0.64], ...
            'BackgroundColor', col_hud, ...
            'ForegroundColor', col_subtxt, ...
            'FontWeight', 'bold', ...
            'FontSize', 8.6, ...
            'HorizontalAlignment', 'right');

        h_pop_spd = uicontrol(h_bar, ...
            'Style', 'popupmenu', ...
            'String', {'1x', '2x', '5x', '10x'}, ...
            'Value', state.speed_idx, ...
            'Units', 'normalized', ...
            'Position', [0.545, 0.14, 0.058, 0.68], ...
            'FontSize', 8.8, ...
            'Tag', 'pop_speed', ...
            'Callback', @on_speed_change);

        uicontrol(h_bar, ...
            'Style', 'text', ...
            'String', 'Mode:', ...
            'Units', 'normalized', ...
            'Position', [0.608, 0.16, 0.040, 0.64], ...
            'BackgroundColor', col_hud, ...
            'ForegroundColor', col_subtxt, ...
            'FontWeight', 'bold', ...
            'FontSize', 8.6, ...
            'HorizontalAlignment', 'right');

        if has_ctrl
            mode_items  = {'Mode 1: Problem 1 + MEKF Tracking', 'Mode 2: Active Control (B-Dot -> Nadir)'};
            mode_enable = 'on';
        else
            mode_items  = {'Mode 1: Problem 1 + MEKF Tracking'};
            mode_enable = 'off';
        end
        h_pop_mode = uicontrol(h_bar, ...
            'Style', 'popupmenu', ...
            'String', mode_items, ...
            'Value', state.mode, ...
            'Enable', mode_enable, ...
            'Units', 'normalized', ...
            'Position', [0.651, 0.14, 0.200, 0.68], ...
            'FontSize', 8.6, ...
            'Tag', 'pop_mode', ...
            'Callback', @on_mode_change);

        uicontrol(h_bar, ...
            'Style', 'text', ...
            'String', 'View:', ...
            'Units', 'normalized', ...
            'Position', [0.855, 0.16, 0.036, 0.64], ...
            'BackgroundColor', col_hud, ...
            'ForegroundColor', col_subtxt, ...
            'FontWeight', 'bold', ...
            'FontSize', 8.6, ...
            'HorizontalAlignment', 'right');

        h_pop_cam = uicontrol(h_bar, ...
            'Style', 'popupmenu', ...
            'String', {'Isometric', 'Nadir View', 'Side View', 'Polar Orbit'}, ...
            'Value', 1, ...
            'Units', 'normalized', ...
            'Position', [0.894, 0.14, 0.098, 0.68], ...
            'FontSize', 8.6, ...
            'Tag', 'pop_cam', ...
            'Callback', @on_camera_change);

        play_timer = timer( ...
            'ExecutionMode', 'fixedSpacing', ...
            'Period', 0.05, ...
            'BusyMode', 'drop', ...
            'TimerFcn', @on_timer_tick);

        set(fig, 'UserData', struct( ...
            'btn_play',  h_btn_play, ...
            'sld_time',  h_sld_time, ...
            'txt_time',  h_txt_time, ...
            'pop_speed', h_pop_spd, ...
            'pop_mode',  h_pop_mode, ...
            'pop_cam',   h_pop_cam, ...
            'axL',       axL, ...
            'axR',       axR, ...
            'axBL',      axBL, ...
            'axBR',      axBR));

        set(fig, 'CloseRequestFcn', @on_close_fig);
        set(fig, 'Resize', 'on');
        set(fig, 'Visible', 'on');
        rotate3d(fig, 'on');
        drawnow;
    else
        close(fig);
        fig = [];
    end

    %% 11. Pack Output Summary Struct
    anim_info = struct();
    if export_media
        anim_info.gif_path           = gif_path;
        anim_info.mp4_path           = actual_mp4_path;
        anim_info.snapshot_path      = snapshot_path;
        anim_info.snapshot_ctrl_path = snapshot_ctrl_path;
        anim_info.num_frames_gif     = num_gif;
        anim_info.num_frames_mp4     = num_mp4_written;
        anim_info.num_frames         = num_gif;
        fprintf(['Exported 3D Mission Control media (%d GIF frames, %d MP4 frames):\n', ...
                 '  GIF  : %s\n  MP4  : %s\n  PNG1 : %s\n  PNG2 : %s\n'], ...
            num_gif, num_mp4_written, gif_path, actual_mp4_path, ...
            snapshot_path, snapshot_ctrl_path);
    else
        anim_info.gif_path           = '';
        anim_info.mp4_path           = '';
        anim_info.snapshot_path      = '';
        anim_info.snapshot_ctrl_path = '';
        anim_info.num_frames_gif     = 0;
        anim_info.num_frames_mp4     = 0;
        anim_info.num_frames         = 0;
    end
    anim_info.fig_handle = fig;

    %% =====================================================================
    %  NESTED INTERACTIVE & RENDERING CALLBACKS
    %  =====================================================================

    function apply_mode_visuals(new_mode)
        if new_mode == 2 && ~has_ctrl
            new_mode = 1;
        end
        state.mode = new_mode;

        if new_mode == 1
            set([h_est_box, h_est_wings], 'Visible', 'on');
            set([h_tgt_box, h_tgt_wings, h_wvec, h_wlbl, h_mvec, h_mlbl, h_phase_badge], 'Visible', 'off');
            legL = legend(axL, [h_chassis, h_est_box, h_fov, h_bvec, h_svec, h_trail3], ...
                {'1U CubeSat (True)', 'MEKF Estimate', 'Nadir Optical FOV', ...
                 'Earth B_{orb}', 'Sun Vector', '+Z_B Trail'}, ...
                'Location', 'southwest', 'FontSize', 7.5, ...
                'Color', col_panel, 'EdgeColor', col_border, 'TextColor', col_txt);
            legL.AutoUpdate = 'off';
        else
            set([h_est_box, h_est_wings], 'Visible', 'off');
            set([h_tgt_box, h_tgt_wings, h_wvec, h_mvec, h_phase_badge], 'Visible', 'on');
            legL = legend(axL, [h_chassis, h_tgt_box, h_wvec, h_mvec, h_bvec, h_trail3], ...
                {'1U CubeSat (Active)', 'Target Nadir Ref', '\omega_{bi} Spin', ...
                 'm_{MTQ} Dipole', 'Earth B_{orb}', '+Z_B Trail'}, ...
                'Location', 'southwest', 'FontSize', 7.5, ...
                'Color', col_panel, 'EdgeColor', col_border, 'TextColor', col_txt);
            legL.AutoUpdate = 'off';
        end

        rebuild_telemetry_strip(new_mode);
    end

    function rebuild_telemetry_strip(mode_id)
        % Rebuild synchronized bottom telemetry plots cleanly (including HandleVisibility='off' objects)
        delete(allchild(axBL));
        delete(allchild(axBR));
        hold(axBL, 'on');
        hold(axBR, 'on');

        if mode_id == 1
            % Bottom-Left: MEKF 3D Attitude Pointing Error [deg] (Log Scale + Eclipse Shading)
            yBL = [0.05, 50];
            ylim(axBL, yBL);
            set(axBL, 'YScale', 'log');
            draw_eclipse_patches(axBL, ecl_intervals, yBL);
            plot(axBL, [t(1), t(end)], [1.0, 1.0], '--', 'Color', [0.55, 0.70, 0.88, 0.55], 'LineWidth', 0.9);
            plot(axBL, t_tele, err_mekf_tele, '-', 'Color', col_emerald, 'LineWidth', 1.6);
            h_curBL = plot(axBL, [t(1), t(1)], yBL, '-', 'Color', [0.95, 0.98, 1.00], 'LineWidth', 1.5);
            h_dotBL = plot(axBL, t(1), err_mekf_tele(1), 'o', 'MarkerSize', 6.5, ...
                'MarkerFaceColor', col_emerald, 'MarkerEdgeColor', 'w', 'LineWidth', 1.1);
            yticks(axBL, [0.1, 1, 10]);
            ylabel(axBL, 'Err [deg]', 'Color', col_subtxt, 'FontSize', 8.4);
            title(axBL, 'MEKF 3D Pointing Error [deg] (Shaded: Eclipse)', ...
                'Color', col_txt, 'FontSize', 8.8, 'FontWeight', 'bold');

            % Bottom-Right: Online Mag Bias Estimates bm_hat vs True [3, 5, 6] uT
            yBR = [-1.0, 8.0];
            set(axBR, 'YScale', 'linear');
            ylim(axBR, yBR);
            draw_eclipse_patches(axBR, ecl_intervals, yBR);
            c_rgb = [1.00, 0.42, 0.42; 0.30, 0.95, 0.54; 0.35, 0.78, 1.00];
            b_true = cfg.base.b(:);
            h_bm = gobjects(1, 3);
            for bi = 1:3
                plot(axBR, [t(1), t(end)], [b_true(bi), b_true(bi)], '--', ...
                    'Color', [c_rgb(bi, :), 0.55], 'LineWidth', 0.95, 'HandleVisibility', 'off');
                h_bm(bi) = plot(axBR, t_tele, bm_hat_tele(bi, :), '-', ...
                    'Color', c_rgb(bi, :), 'LineWidth', 1.45);
            end
            h_curBR = plot(axBR, [t(1), t(1)], yBR, '-', 'Color', [0.95, 0.98, 1.00], 'LineWidth', 1.5, 'HandleVisibility', 'off');
            h_dotBR = plot(axBR, t(1)*ones(1, 3), bm_hat_tele(:, 1)', 'o', 'MarkerSize', 5.5, ...
                'MarkerFaceColor', col_gold, 'MarkerEdgeColor', 'w', 'LineWidth', 1.0, 'HandleVisibility', 'off');
            yticks(axBR, [0, 3, 5, 6, 8]);
            ylabel(axBR, 'b_m [\muT]', 'Color', col_subtxt, 'FontSize', 8.4);
            title(axBR, sprintf('Online Mag Bias b_{m,hat} [\\muT] vs True [%.0f, %.0f, %.0f]', ...
                b_true(1), b_true(2), b_true(3)), ...
                'Color', col_txt, 'FontSize', 8.8, 'FontWeight', 'bold');
            legBR = legend(axBR, h_bm, {'b_x', 'b_y', 'b_z'}, ...
                'Location', 'southeast', 'Orientation', 'horizontal', ...
                'FontSize', 7.4, 'Color', col_hud, 'EdgeColor', col_border, 'TextColor', col_txt);
            legBR.AutoUpdate = 'off';
        else
            % Bottom-Left: Active Control Body Angular Rate ||w_bi|| [deg/s]
            yBL  = [0, w_ctrl_ymax];
            t_sw = cfg.ctrl_t_switch;
            set(axBL, 'YScale', 'linear', 'YTickMode', 'auto');
            ylim(axBL, yBL);
            draw_eclipse_patches(axBL, ecl_intervals, yBL);
            plot(axBL, [t_sw, t_sw], yBL, '--', 'Color', col_cyan, 'LineWidth', 1.3);
            plot(axBL, t_tele, w_ctrl_tele, '-', 'Color', col_orange, 'LineWidth', 1.7);
            text(axBL, t_sw + 80, 0.84 * w_ctrl_ymax, sprintf('Switch %.0f s', t_sw), ...
                'Color', col_cyan, 'FontSize', 7.6, 'FontWeight', 'bold');
            h_curBL = plot(axBL, [t(1), t(1)], yBL, '-', 'Color', [0.95, 0.98, 1.00], 'LineWidth', 1.5);
            h_dotBL = plot(axBL, t(1), w_ctrl_tele(1), 'o', 'MarkerSize', 6.5, ...
                'MarkerFaceColor', col_orange, 'MarkerEdgeColor', 'w', 'LineWidth', 1.1);
            ylabel(axBL, '||\omega|| [deg/s]', 'Color', col_subtxt, 'FontSize', 8.4);
            title(axBL, 'Active Control: Body Rate ||\omega_{bi}|| [deg/s] (B-Dot \rightarrow Nadir)', ...
                'Color', col_txt, 'FontSize', 8.8, 'FontWeight', 'bold');

            % Bottom-Right: Active Control Nadir Pointing Error [deg] (Log Scale, < 0.1 deg target)
            yBR = [2e-3, 250];
            ylim(axBR, yBR);
            set(axBR, 'YScale', 'log');
            draw_eclipse_patches(axBR, ecl_intervals, yBR);
            plot(axBR, [t(1), t(end)], [0.1, 0.1], '--', 'Color', col_emerald, 'LineWidth', 1.1);
            plot(axBR, [t_sw, t_sw], yBR, '--', 'Color', col_cyan, 'LineWidth', 1.3);
            plot(axBR, t_tele, err_ctrl_tele, '-', 'Color', col_cyan, 'LineWidth', 1.7);
            text(axBR, 3700, 0.28, 'Target < 0.1^\circ', ...
                'Color', col_emerald, 'FontSize', 7.6, 'FontWeight', 'bold');
            h_curBR = plot(axBR, [t(1), t(1)], yBR, '-', 'Color', [0.95, 0.98, 1.00], 'LineWidth', 1.5);
            h_dotBR = plot(axBR, t(1), err_ctrl_tele(1), 'o', 'MarkerSize', 6.5, ...
                'MarkerFaceColor', col_cyan, 'MarkerEdgeColor', 'w', 'LineWidth', 1.1);
            yticks(axBR, [1e-2, 1e-1, 1, 10, 100]);
            ylabel(axBR, 'Nadir [deg]', 'Color', col_subtxt, 'FontSize', 8.4);
            title(axBR, 'Active Control: Nadir Pointing Error [deg] (Log Scale)', ...
                'Color', col_txt, 'FontSize', 8.8, 'FontWeight', 'bold');
            legend(axBR, 'off');
        end

        xlim(axBL, [t(1), t(end)]);
        xlim(axBR, [t(1), t(end)]);
        hold(axBL, 'off');
        hold(axBR, 'off');
    end

    function update_frame(k, fast_draw)
        k = max(1, min(num_pts, round(k)));
        state.k = k;

        % Select active spacecraft quaternion & boresight trail
        if state.mode == 2 && has_ctrl
            A_body = quat2dcm_passive(ctrl.q(:, k));
            z_src  = z_tip_m2;
        else
            A_body = quat2dcm_passive(p2.q(:, k));
            z_src  = z_tip_m1;
        end

        % 1) Update 1U CubeSat Solid CAD Patches & Antennas
        set(h_chassis,   'Vertices', geom.V_chassis   * A_body);
        set(h_rails,     'Vertices', geom.V_rails     * A_body);
        set(h_mli,       'Vertices', geom.V_mli       * A_body);
        set(h_wings,     'Vertices', geom.V_wings     * A_body);
        V_grid = geom.V_wing_grid * A_body;
        set(h_wgrid,     'XData', V_grid(:, 1), 'YData', V_grid(:, 2), 'ZData', V_grid(:, 3));
        set(h_barrel,    'Vertices', geom.V_barrel    * A_body);
        set(h_lens,      'Vertices', geom.V_lens      * A_body);
        set(h_fov,       'Vertices', geom.V_fov       * A_body);
        set(h_rws,       'Vertices', geom.V_rws       * A_body);
        set(h_dss_bezel, 'Vertices', geom.V_dss_bezel * A_body);
        set(h_dss_glass, 'Vertices', geom.V_dss_glass * A_body);
        V_ant = geom.V_ant * A_body;
        set(h_ant,       'XData', V_ant(:, 1), 'YData', V_ant(:, 2), 'ZData', V_ant(:, 3));

        % Update Luminous Body-Frame RGB Axes
        xb = 1.32 * A_body(1, :);
        yb = 1.82 * A_body(2, :);
        zb = 1.56 * A_body(3, :);
        set(h_xb, 'XData', [0, xb(1)], 'YData', [0, xb(2)], 'ZData', [0, xb(3)]);
        set(h_yb, 'XData', [0, yb(1)], 'YData', [0, yb(2)], 'ZData', [0, yb(3)]);
        set(h_zb, 'XData', [0, zb(1)], 'YData', [0, zb(2)], 'ZData', [0, zb(3)]);
        set(h_xb_lbl, 'Position', 1.10 * xb);
        set(h_yb_lbl, 'Position', 1.08 * yb);
        set(h_zb_lbl, 'Position', 1.08 * zb);

        % Update Fading 3D +Z_B Boresight Tip-Trajectory Ribbon (trailing 360 s)
        k_start   = max(1, k - 3600);
        trail_idx = unique([k_start:45:k, k]);
        n_tr      = numel(trail_idx);
        if n_tr >= 4
            i1 = max(2, round(n_tr / 3));
            i2 = max(i1 + 1, round(2 * n_tr / 3));
            pts1 = z_src(:, trail_idx(1:i1));
            pts2 = z_src(:, trail_idx(i1:i2));
            pts3 = z_src(:, trail_idx(i2:end));
            set(h_trail1, 'XData', pts1(1, :), 'YData', pts1(2, :), 'ZData', pts1(3, :));
            set(h_trail2, 'XData', pts2(1, :), 'YData', pts2(2, :), 'ZData', pts2(3, :));
            set(h_trail3, 'XData', pts3(1, :), 'YData', pts3(2, :), 'ZData', pts3(3, :));
        else
            pts3 = z_src(:, trail_idx);
            set(h_trail1, 'XData', nan, 'YData', nan, 'ZData', nan);
            set(h_trail2, 'XData', nan, 'YData', nan, 'ZData', nan);
            set(h_trail3, 'XData', pts3(1, :), 'YData', pts3(2, :), 'ZData', pts3(3, :));
        end

        % 2) Update Environmental Vectors (B_orb & Sun + ECLIPSE Badge)
        b_o = p4.H_o(:, k);
        set(h_bvec, 'UData', 1.82*b_o(1), 'VData', 1.82*b_o(2), 'WData', 1.82*b_o(3));
        set(h_blbl, 'Position', [2.04*b_o(1), 2.04*b_o(2), 2.04*b_o(3)]);

        is_ecl = env.in_eclipse(k);
        if is_ecl
            set(h_svec,      'Visible', 'off');
            set(h_slbl,      'Visible', 'off');
            set(h_ecl_badge, 'Visible', 'on');
            illum_str = 'ECLIPSE';
        else
            s_o = env.sun_orb(:, k);
            set(h_svec, 'UData', 1.92*s_o(1), 'VData', 1.92*s_o(2), 'WData', 1.92*s_o(3), 'Visible', 'on');
            set(h_slbl, 'Position', [2.14*s_o(1), 2.14*s_o(2), 2.14*s_o(3)], 'Visible', 'on');
            set(h_ecl_badge, 'Visible', 'off');
            illum_str = 'SUNLIT';
        end

        % 3) Update Mode-Specific Overlays, Titles & HUD
        if state.mode == 1
            A_est = quat2dcm_passive(mekf.q_hat(:, k));
            set(h_est_box,   'Vertices', geom.V_est_box   * A_est);
            set(h_est_wings, 'Vertices', geom.V_est_wings * A_est);

            bm_k  = mekf.bm_hat(:, k);
            err_k = mekf.err_att_deg(k);
            set(h_titleL, 'String', { ...
                'Orbit Frame 1U CubeSat Attitude (Solid True vs Emerald MEKF)'; ...
                sprintf('t = %4.0f s  |  MEKF Err = %.2f^\\circ  |  b_{m,hat} = [%.2f, %.2f, %.2f] \\muT', ...
                    t(k), err_k, bm_k(1), bm_k(2), bm_k(3))});
            set(h_hud, 'String', sprintf('MODE 1: MEKF TRACKING   |   t = %4.0f s (%.1f min)   |   %s   |   Err: %.2f^\\circ', ...
                t(k), t(k)/60, illum_str, err_k));
        else
            % Transform Body-frame w_bi and m_mtq into Orbit Frame via A_body'
            % Scale with clear minimum shaft length outside CubeSat chassis (+-0.485)
            w_orb  = A_body' * ctrl.w_bi(:, k);
            w_norm = norm(w_orb);
            if w_norm > 2e-3
                len_w = 0.82 + 1.12 * min(1.0, (w_norm / 0.10)^0.45);
                w_vis = (len_w / w_norm) * w_orb;
                set(h_wvec, 'UData', w_vis(1), 'VData', w_vis(2), 'WData', w_vis(3), 'Visible', 'on');
                set(h_wlbl, 'Position', 1.12 * w_vis', 'Visible', 'on');
            else
                set([h_wvec, h_wlbl], 'Visible', 'off');
            end

            m_orb  = A_body' * ctrl.m_mtq(:, k);
            m_norm = norm(m_orb);
            if m_norm > 5e-4
                len_m = 0.80 + 1.08 * min(1.0, (m_norm / 0.016)^0.45);
                m_vis = (len_m / m_norm) * m_orb;
                set(h_mvec, 'UData', m_vis(1), 'VData', m_vis(2), 'WData', m_vis(3), 'Visible', 'on');
                set(h_mlbl, 'Position', 1.12 * m_vis', 'Visible', 'on');
            else
                set([h_mvec, h_mlbl], 'Visible', 'off');
            end

            if ctrl.phase(k) == 1
                phase_short = 'PHASE A: B-DOT';
                set(h_phase_badge, ...
                    'String', 'PHASE A: B-DOT DETUMBLING', ...
                    'BackgroundColor', [0.84, 0.48, 0.06], ...
                    'EdgeColor', [1.00, 0.80, 0.35], ...
                    'Visible', 'on');
            else
                phase_short = 'PHASE B: NADIR';
                set(h_phase_badge, ...
                    'String', 'PHASE B: NADIR POINTING', ...
                    'BackgroundColor', [0.06, 0.58, 0.36], ...
                    'EdgeColor', [0.42, 0.96, 0.72], ...
                    'Visible', 'on');
            end

            h_rw_mNms = norm(ctrl.h_rw(:, k)) * 1e3;
            set(h_titleL, 'String', { ...
                'Orbit Frame Active Control (Solid CubeSat vs Cyan Target Nadir)'; ...
                sprintf('t = %4.0f s  |  ||\\omega|| = %.2f^\\circ/s  |  Nadir Err = %.2f^\\circ  |  ||h_{rw}|| = %.2f mNms', ...
                    t(k), ctrl.w_norm_deg_s(k), ctrl.pointing_err_deg(k), h_rw_mNms)});
            set(h_hud, 'String', sprintf('MODE 2: %s   |   t = %4.0f s (%.1f min)   |   %s   |   Err: %.2f^\\circ', ...
                phase_short, t(k), t(k)/60, illum_str, ctrl.pointing_err_deg(k)));
        end

        % 4) Update Right Panel: Rotating Textured Earth, Dipole Lines & Satellite Swath
        gmst_k = gmst_vec(k);
        cg = cos(gmst_k);
        sg = sin(gmst_k);
        nx =  cg * earth.xe - sg * earth.ye;
        ny =  sg * earth.xe + cg * earth.ye;
        nz =  earth.ze;
        set(h_earth, 'XData', R_E * nx, 'YData', R_E * ny, 'ZData', R_E * nz, ...
            'CData', shade_earth_rgb(earth.albedo, nx, ny, nz, s_eci));

        xd = cg * dip.x - sg * dip.y;
        yd = sg * dip.x + cg * dip.y;
        set(h_dipole, 'XData', xd, 'YData', yd);

        r_k  = env.r_eci(:, k) / 1000;
        u_r  = r_k / norm(r_k);
        p_sb = 1.008 * R_E * u_r;
        [fp_ring, fp_coneV, ~] = compute_footprint(r_k, u_r, R_E, deg2rad(7.0), 24);

        set(h_sat,     'XData', r_k(1),           'YData', r_k(2),           'ZData', r_k(3));
        set(h_nadir,   'XData', [p_sb(1), r_k(1)], 'YData', [p_sb(2), r_k(2)], 'ZData', [p_sb(3), r_k(3)]);
        set(h_fp_ring, 'XData', fp_ring(1, :),    'YData', fp_ring(2, :),    'ZData', fp_ring(3, :));
        set(h_fp_cone, 'Vertices', fp_coneV);

        gmst_deg_mod = mod(rad2deg(gmst_k), 360);
        set(h_titleR, 'String', { ...
            sprintf('Rotating 3D Earth (ECI) — LEO h = %.0f km, i = %.1f^\\circ', ...
                cfg.base.alt_km, cfg.base.inc_deg); ...
            sprintf('Status: %s  |  Lat %+5.1f^\\circ, Lon %+6.1f^\\circ  |  GMST %.1f^\\circ', ...
                illum_str, lat_deg(k), lon_deg(k), gmst_deg_mod)});

        % 5) Update Synchronized Bottom Telemetry Cursors
        tk = t(k);
        set(h_curBL, 'XData', [tk, tk]);
        set(h_curBR, 'XData', [tk, tk]);
        if state.mode == 1
            set(h_dotBL, 'XData', tk, 'YData', max(1e-3, mekf.err_att_deg(k)));
            set(h_dotBR, 'XData', tk * ones(1, 3), 'YData', mekf.bm_hat(:, k)');
        else
            set(h_dotBL, 'XData', tk, 'YData', ctrl.w_norm_deg_s(k));
            set(h_dotBR, 'XData', tk, 'YData', max(1e-3, ctrl.pointing_err_deg(k)));
        end

        % 6) Sync Interactive Controls if Created
        if ~isempty(h_sld_time) && isvalid(h_sld_time)
            set(h_sld_time, 'Value', tk);
            set(h_txt_time, 'String', sprintf('t = %4.0f / %.0f s', tk, t(end)));
        end

        if fast_draw
            drawnow limitrate;
        end
    end

    function on_play_pause(~, ~)
        if isempty(play_timer) || ~isvalid(play_timer)
            return;
        end
        if state.is_playing
            stop(play_timer);
            state.is_playing = false;
            set(h_btn_play, 'String', 'Play', 'BackgroundColor', [0.10, 0.42, 0.64]);
        else
            state.is_playing = true;
            set(h_btn_play, 'String', 'Pause', 'BackgroundColor', [0.76, 0.24, 0.16]);
            start(play_timer);
        end
    end

    function on_timer_tick(~, ~)
        if isempty(fig) || ~isvalid(fig)
            if ~isempty(play_timer) && isvalid(play_timer)
                stop(play_timer);
                delete(play_timer);
            end
            return;
        end
        step_k = state.speed_steps(state.speed_idx);
        k_next = state.k + step_k;
        if k_next > num_pts
            k_next = 1;
        end
        update_frame(k_next, true);
    end

    function on_slider_change(src, ~)
        t_sel = get(src, 'Value');
        [~, k_near] = min(abs(t - t_sel));
        update_frame(k_near, true);
    end

    function on_speed_change(src, ~)
        val = get(src, 'Value');
        state.speed_idx = max(1, min(numel(state.speed_steps), val));
    end

    function on_mode_change(src, ~)
        val = get(src, 'Value');
        apply_mode_visuals(val);
        update_frame(state.k, true);
    end

    function on_camera_change(src, ~)
        val = get(src, 'Value');
        switch val
            case 1 % Isometric
                view(axL, 38, 24);
                view(axR, 38, 22);
            case 2 % Nadir View
                view(axL, 28, 72);
                view(axR, 118, 20);
            case 3 % Side View
                view(axL, 0, 8);
                view(axR, 0, 5);
            case 4 % Polar Orbit
                view(axL, 90, 26);
                view(axR, 35, 82);
        end
        drawnow limitrate;
    end

    function on_close_fig(~, ~)
        try
            if ~isempty(play_timer) && isvalid(play_timer)
                stop(play_timer);
                delete(play_timer);
            end
        catch
        end
        if ~isempty(fig) && isvalid(fig)
            delete(fig);
        end
    end
end

%% =========================================================================
%  LOCAL PURE HELPER FUNCTIONS (MATH, 3D CAD GEOMETRY & EARTH GRAPHICS)
%  =========================================================================

function A = quat2dcm_passive(q)
% Passive Orbit->Body DCM from scalar-first unit quaternion q = [qs; qv]:
%   A(q) = (qs^2 - qv'*qv)*I3 + 2*(qv*qv') - 2*qs*skew(qv)
    qn = norm(q);
    if qn > 0
        q = q / qn;
    else
        q = [1; 0; 0; 0];
    end
    qs = q(1); qx = q(2); qy = q(3); qz = q(4);

    A = [qs^2 + qx^2 - qy^2 - qz^2,   2*(qx*qy + qs*qz),             2*(qx*qz - qs*qy); ...
         2*(qx*qy - qs*qz),           qs^2 - qx^2 + qy^2 - qz^2,     2*(qy*qz + qs*qx); ...
         2*(qx*qz + qs*qy),           2*(qy*qz - qs*qx),             qs^2 - qx^2 - qy^2 + qz^2];
end

function Z_orb = quat_z_body_in_orb(q_mat)
% Vectorized orbit-frame coordinates of Body +Z_B unit vector: A(q)' * [0; 0; 1]
    qn = sqrt(sum(q_mat.^2, 1));
    qn(qn == 0) = 1;
    qs = q_mat(1, :) ./ qn;
    qx = q_mat(2, :) ./ qn;
    qy = q_mat(3, :) ./ qn;
    qz = q_mat(4, :) ./ qn;

    Z_orb = [2*(qx.*qz + qs.*qy); ...
             2*(qy.*qz - qs.*qx); ...
             qs.^2 - qx.^2 - qy.^2 + qz.^2];
end

function geom = build_cubesat_geometry()
% Build detailed multi-material 1U CubeSat 3D meshes in Body Frame coordinates.

    % 1) Core dark structural body [-0.455, 0.455]^3
    [geom.V_chassis, geom.F_chassis] = make_box([-0.455, 0.455], [-0.455, 0.455], [-0.455, 0.455]);

    % 2) Brushed Silver Aluminum Corner Rails (12 structural edge rails)
    Vr = zeros(0, 3);
    Fr = zeros(0, 4);
    rw = 0.055;
    c0 = 0.485;
    % 4 rails along Z
    for sx = [-1, 1]
        for sy = [-1, 1]
            [Vb, Fb] = make_box(sort([sx*(c0-rw), sx*c0]), sort([sy*(c0-rw), sy*c0]), [-c0, c0]);
            [Vr, Fr] = append_mesh(Vr, Fr, Vb, Fb);
        end
    end
    % 4 rails along X
    for sy = [-1, 1]
        for sz = [-1, 1]
            [Vb, Fb] = make_box([-c0, c0], sort([sy*(c0-rw), sy*c0]), sort([sz*(c0-rw), sz*c0]));
            [Vr, Fr] = append_mesh(Vr, Fr, Vb, Fb);
        end
    end
    % 4 rails along Y
    for sx = [-1, 1]
        for sz = [-1, 1]
            [Vb, Fb] = make_box(sort([sx*(c0-rw), sx*c0]), [-c0, c0], sort([sz*(c0-rw), sz*c0]));
            [Vr, Fr] = append_mesh(Vr, Fr, Vb, Fb);
        end
    end
    geom.V_rails = Vr;
    geom.F_rails = Fr;

    % 3) Gold MLI Thermal Blanket Accents (recessed panels + solar wing hinges & endcaps)
    Vm = zeros(0, 3);
    Fm = zeros(0, 4);
    % Gold MLI panels on -X_B, +X_B (lower band), +Z_B collar, and -Z_B baseplate
    [Vb, Fb] = make_box([-0.468, -0.455], [-0.36, 0.36], [-0.36, 0.36]);
    [Vm, Fm] = append_mesh(Vm, Fm, Vb, Fb);
    [Vb, Fb] = make_box([ 0.455,  0.468], [-0.36, 0.36], [-0.36, -0.08]);
    [Vm, Fm] = append_mesh(Vm, Fm, Vb, Fb);
    [Vb, Fb] = make_box([-0.36, 0.36], [-0.36, 0.36], [0.455, 0.468]);
    [Vm, Fm] = append_mesh(Vm, Fm, Vb, Fb);
    [Vb, Fb] = make_box([-0.36, 0.36], [-0.36, 0.36], [-0.468, -0.455]);
    [Vm, Fm] = append_mesh(Vm, Fm, Vb, Fb);
    % Gold solar wing deployment hinge knuckles (+/- Y_B) and outer wing tips
    for sy = [-1, 1]
        for hx = [-0.24, 0.24]
            [Vb, Fb] = make_box([hx-0.04, hx+0.04], sort([sy*0.46, sy*0.54]), [-0.04, 0.04]);
            [Vm, Fm] = append_mesh(Vm, Fm, Vb, Fb);
        end
        [Vb, Fb] = make_box([-0.40, 0.40], sort([sy*1.56, sy*1.61]), [-0.030, 0.030]);
        [Vm, Fm] = append_mesh(Vm, Fm, Vb, Fb);
    end
    geom.V_mli = Vm;
    geom.F_mli = Fm;

    % 4) Deployable Deep Navy Photovoltaic Solar Wings (+/- Y_B)
    [V_wL, F_wL] = make_box([-0.39, 0.39], [-1.56, -0.52], [-0.024, 0.024]);
    [V_wR, F_wR] = make_box([-0.39, 0.39], [ 0.52,  1.56], [-0.024, 0.024]);
    geom.V_wings = [V_wL; V_wR];
    geom.F_wings = [F_wL; F_wR + size(V_wL, 1)];

    % Fine Silver Solar Cell Gridlines on top & bottom wing surfaces (NaN-separated)
    y_div = [0.73, 0.94, 1.15, 1.36];
    x_div = [-0.195, 0.0, 0.195];
    n_seg_grid = 2 * 2 * (numel(y_div) + numel(x_div));
    grid_pts   = nan(3 * n_seg_grid, 3);
    row = 1;
    for sy = [-1, 1]
        for z_s = [-0.026, 0.026]
            for yi = 1:numel(y_div)
                yv = sy * y_div(yi);
                grid_pts(row:row+1, :) = [-0.39, yv, z_s; 0.39, yv, z_s];
                row = row + 3;
            end
            for xi = 1:numel(x_div)
                xv = x_div(xi);
                grid_pts(row:row+1, :) = [xv, sy*0.52, z_s; xv, sy*1.56, z_s];
                row = row + 3;
            end
        end
    end
    geom.V_wing_grid = grid_pts;

    % 5) Nadir Optical Telescope Barrel (+Z_B), Lens Glass & Translucent Cyan FOV Cone
    n_seg = 20;
    [geom.V_barrel, geom.F_barrel] = make_frustum(0.18, 0.24, 0.468, 0.78, n_seg);
    ang = linspace(0, 2*pi, n_seg + 1);
    ang = ang(1:n_seg)';
    geom.V_lens = [0.19 * cos(ang), 0.19 * sin(ang), 0.76 * ones(n_seg, 1)];
    geom.F_lens = 1:n_seg;
    [geom.V_fov, geom.F_fov] = make_frustum(0.20, 0.62, 0.78, 1.92, 24);

    % 6) 3 Miniature Orthogonal Reaction Wheel Discs (copper/steel hubs on -Z_B deck)
    Vw = zeros(0, 3);
    Fw = zeros(0, 3);
    [Vd1, Fd1] = make_wheel_disc([ 0.00,  0.00, -0.525], 3, 0.16, 0.055, 16);
    [Vw, Fw]   = append_mesh(Vw, Fw, Vd1, Fd1);
    [Vd2, Fd2] = make_wheel_disc([ 0.22,  0.00, -0.555], 1, 0.11, 0.045, 16);
    [Vw, Fw]   = append_mesh(Vw, Fw, Vd2, Fd2);
    [Vd3, Fd3] = make_wheel_disc([ 0.00,  0.22, -0.555], 2, 0.11, 0.045, 16);
    [Vw, Fw]   = append_mesh(Vw, Fw, Vd3, Fd3);
    geom.V_rws = Vw;
    geom.F_rws = Fw;

    % 7) Digital Sun Sensor (DSS) Gold Bezel + Dark Photodiode Aperture on +X_B Face
    [geom.V_dss_bezel, geom.F_dss_bezel] = make_box([0.455, 0.505], [-0.15, 0.15], [0.06, 0.34]);
    geom.V_dss_glass = [0.508, -0.105, 0.105; ...
                        0.508,  0.105, 0.105; ...
                        0.508,  0.105, 0.295; ...
                        0.508, -0.105, 0.295];
    geom.F_dss_glass = [1, 2, 3, 4];

    % 8) 4 Canted UHF Dipole Whip Antennas extending from -Z_B corners
    ant_pts = nan(12, 3);
    corners = [ 0.44,  0.44; -0.44,  0.44; -0.44, -0.44;  0.44, -0.44];
    for ai = 1:4
        cx = corners(ai, 1);
        cy = corners(ai, 2);
        base_r = 3*(ai - 1) + 1;
        ant_pts(base_r:base_r+1, :) = [cx, cy, -0.47; 1.82*cx, 1.82*cy, -1.04];
    end
    geom.V_ant = ant_pts;

    % 9) Slightly Oversized Wireframe (used for MEKF Estimate & Target Nadir Reference)
    [geom.V_est_box, ~] = make_box([-0.535, 0.535], [-0.535, 0.535], [-0.535, 0.535]);
    geom.V_est_wings = [ ...
        -0.42, -1.64, 0;   0.42, -1.64, 0;   0.42, -0.535, 0;  -0.42, -0.535, 0; ...
        -0.42,  0.535, 0;  0.42,  0.535, 0;  0.42,  1.64, 0;   -0.42,  1.64, 0];
    geom.F_est_wings = [1, 2, 3, 4; 5, 6, 7, 8];
end

function [V_all, F_all] = append_mesh(V_all, F_all, V_new, F_new)
% Concatenate vertex/face mesh arrays with index offset.
    offset = size(V_all, 1);
    V_all  = [V_all; V_new];
    F_all  = [F_all; F_new + offset];
end

function [V, F] = make_box(xlims, ylims, zlims)
% Return 8 vertices and 6 quad faces for an axis-aligned 3D rectangular prism.
    x0 = xlims(1); x1 = xlims(2);
    y0 = ylims(1); y1 = ylims(2);
    z0 = zlims(1); z1 = zlims(2);
    V = [x0, y0, z0; x1, y0, z0; x1, y1, z0; x0, y1, z0; ...
         x0, y0, z1; x1, y0, z1; x1, y1, z1; x0, y1, z1];
    F = [1, 2, 3, 4; 5, 6, 7, 8; ...
         1, 2, 6, 5; 3, 4, 8, 7; ...
         2, 3, 7, 6; 4, 1, 5, 8];
end

function [V, F] = make_frustum(r_bot, r_top, z_bot, z_top, n_seg)
% Return open conical frustum vertices and quad faces along +Z.
    ang   = linspace(0, 2*pi, n_seg + 1);
    ang   = ang(1:n_seg)';
    V_bot = [r_bot * cos(ang), r_bot * sin(ang), z_bot * ones(n_seg, 1)];
    V_top = [r_top * cos(ang), r_top * sin(ang), z_top * ones(n_seg, 1)];
    V     = [V_bot; V_top];
    F     = zeros(n_seg, 4);
    for idx = 1:n_seg
        nxt = mod(idx, n_seg) + 1;
        F(idx, :) = [idx, nxt, n_seg + nxt, n_seg + idx];
    end
end

function [V, F] = make_wheel_disc(center, axis_id, radius, thick, n_seg)
% Return closed triangulated cylindrical flywheel disc centered at `center`.
    ang = linspace(0, 2*pi, n_seg + 1);
    ang = ang(1:n_seg)';
    ca  = radius * cos(ang);
    sa  = radius * sin(ang);
    ht  = 0.5 * thick;

    V_loc = zeros(2*n_seg + 2, 3);
    V_loc(1:n_seg, :)           = [ca, sa, -ht * ones(n_seg, 1)];
    V_loc(n_seg+1:2*n_seg, :)   = [ca, sa,  ht * ones(n_seg, 1)];
    V_loc(2*n_seg + 1, :)       = [0, 0, -ht];
    V_loc(2*n_seg + 2, :)       = [0, 0,  ht];

    if axis_id == 1
        V_rot = [V_loc(:, 3), V_loc(:, 1), V_loc(:, 2)];
    elseif axis_id == 2
        V_rot = [V_loc(:, 1), V_loc(:, 3), V_loc(:, 2)];
    else
        V_rot = V_loc;
    end
    V = V_rot + center;

    F = zeros(4 * n_seg, 3);
    c_bot = 2 * n_seg + 1;
    c_top = 2 * n_seg + 2;
    row = 1;
    for idx = 1:n_seg
        nxt = mod(idx, n_seg) + 1;
        F(row, :)   = [idx, nxt, n_seg + nxt];
        F(row+1, :) = [idx, n_seg + nxt, n_seg + idx];
        F(row+2, :) = [c_bot, nxt, idx];
        F(row+3, :) = [c_top, n_seg + idx, n_seg + nxt];
        row = row + 4;
    end
end

function earth = build_earth_mesh(n_lat, n_lon)
% Build unit ECEF sphere (n_lat+1 x n_lon+1) and realistic RGB Earth albedo
% using MATLAB built-in topo.mat (with procedural continent fallback).
    lat_vec = linspace(-pi/2, pi/2, n_lat + 1)';
    lon_vec = linspace(0, 2*pi, n_lon + 1);
    [LON, LAT] = meshgrid(lon_vec, lat_vec);

    earth.xe = cos(LAT) .* cos(LON);
    earth.ye = cos(LAT) .* sin(LON);
    earth.ze = sin(LAT);

    elev = [];
    try
        S = load('topo.mat', 'topo');
        if isfield(S, 'topo') && size(S.topo, 1) >= 90 && size(S.topo, 2) >= 180
            tp = double(S.topo);
            [n_r, n_c] = size(tp);
            lat_t = linspace(-90 + 90/n_r, 90 - 90/n_r, n_r);
            lon_t = linspace(180/n_c, 360 - 180/n_c, n_c);
            lon_ext = [lon_t(end) - 360, lon_t, lon_t(1) + 360];
            tp_ext  = [tp(:, end), tp, tp(:, 1)];
            elev = interp2(lon_ext, lat_t, tp_ext, rad2deg(LON), rad2deg(LAT), 'linear');
            elev(isnan(elev)) = -2000;
        end
    catch
        elev = [];
    end

    % Procedural continent elevation fallback if topo.mat is unavailable
    if isempty(elev)
        elev = -1200 + 2600 * ( ...
            0.55 * sin(2*LON - 0.5) .* cos(LAT - 0.15) + ...
            0.35 * cos(3*LON + 1.1) .* cos(2*LAT) + ...
            0.25 * sin(5*LON - 0.7) .* sin(3*LAT + 0.4) + ...
            0.20 * cos(4*LAT - 0.3));
    end

    % Realistic Satellite-Imagery Elevation & Latitude RGB Albedo
    abs_lat = abs(rad2deg(LAT));
    R = zeros(size(elev));
    G = zeros(size(elev));
    B = zeros(size(elev));

    % Ocean bathymetry: deep navy -> mid cobalt -> coastal turquoise
    is_sea = elev < 0;
    s_t    = max(0, min(1, (elev + 4500) / 4500));
    s_sh   = max(0, min(1, (elev + 400) / 400));
    R(is_sea) = 0.03 + 0.05 * s_t(is_sea) + 0.06 * s_sh(is_sea);
    G(is_sea) = 0.13 + 0.18 * s_t(is_sea) + 0.24 * s_sh(is_sea);
    B(is_sea) = 0.34 + 0.24 * s_t(is_sea) + 0.14 * s_sh(is_sea);

    % Land topography: lush lowlands -> subtropical arid tan -> highlands -> snow peaks
    is_land = ~is_sea;
    h_n = max(0, min(1, elev / 3800));
    arid_w = exp(-((abs_lat - 24) / 10).^2) .* max(0, 1 - elev / 2000) * 0.65;

    r_green = 0.17 + 0.44 * h_n;
    g_green = 0.46 + 0.06 * h_n - 0.08 * (h_n.^2);
    b_green = 0.20 + 0.24 * h_n;

    r_land = r_green .* (1 - arid_w) + 0.72 * arid_w;
    g_land = g_green .* (1 - arid_w) + 0.62 * arid_w;
    b_land = b_green .* (1 - arid_w) + 0.40 * arid_w;

    % High alpine peaks -> snow
    snow_w = max(0, min(1, (elev - 2600) / 1600));
    R(is_land) = r_land(is_land) .* (1 - snow_w(is_land)) + 0.90 * snow_w(is_land);
    G(is_land) = g_land(is_land) .* (1 - snow_w(is_land)) + 0.92 * snow_w(is_land);
    B(is_land) = b_land(is_land) .* (1 - snow_w(is_land)) + 0.96 * snow_w(is_land);

    % Polar ice caps (Antarctica + Arctic sea ice)
    ice_land = is_land & (abs_lat > 68);
    w_il = max(0, min(1, (abs_lat - 68) / 10));
    R(ice_land) = R(ice_land) .* (1 - w_il(ice_land)) + 0.88 * w_il(ice_land);
    G(ice_land) = G(ice_land) .* (1 - w_il(ice_land)) + 0.92 * w_il(ice_land);
    B(ice_land) = B(ice_land) .* (1 - w_il(ice_land)) + 0.97 * w_il(ice_land);

    ice_sea = is_sea & (abs_lat > 79);
    w_is = max(0, min(1, (abs_lat - 79) / 8)) * 0.85;
    R(ice_sea) = R(ice_sea) .* (1 - w_is(ice_sea)) + 0.82 * w_is(ice_sea);
    G(ice_sea) = G(ice_sea) .* (1 - w_is(ice_sea)) + 0.88 * w_is(ice_sea);
    B(ice_sea) = B(ice_sea) .* (1 - w_is(ice_sea)) + 0.95 * w_is(ice_sea);

    earth.albedo = cat(3, max(0, min(1, R)), max(0, min(1, G)), max(0, min(1, B)));
end

function C_lit = shade_earth_rgb(albedo, nx, ny, nz, s_eci)
% Compute physical day/night terminator shading + subtle warm amber twilight band.
    dot_s    = nx * s_eci(1) + ny * s_eci(2) + nz * s_eci(3);
    illum    = max(0.16, min(1.0, 0.16 + 0.88 * max(0, dot_s).^0.72));
    twilight = exp(-((dot_s + 0.015) / 0.105).^2);

    C_lit = zeros(size(albedo));
    C_lit(:, :, 1) = min(1.0, albedo(:, :, 1) .* illum + 0.19 * twilight);
    C_lit(:, :, 2) = min(1.0, albedo(:, :, 2) .* illum + 0.085 * twilight);
    C_lit(:, :, 3) = min(1.0, albedo(:, :, 3) .* illum + 0.015 * twilight);
end

function dip = build_dipole_lines(R_E, L_shell, eps_rad, n_shells)
% Build 8 symmetric tilted geomagnetic dipole shells r = L*R_E*sin^2(theta)
% in ECEF coordinates (NaN-separated for single-handle GMST rotation).
    th_min = asin(sqrt(1.0 / L_shell));
    th     = linspace(th_min, pi - th_min, 52);
    r_sh   = L_shell * R_E * (sin(th).^2);
    n_p    = numel(th);

    ce = cos(eps_rad);
    se = sin(eps_rad);
    R_tilt = [ce, 0, se; 0, 1, 0; -se, 0, ce];

    tot = n_shells * (n_p + 1);
    dip.x = nan(1, tot);
    dip.y = nan(1, tot);
    dip.z = nan(1, tot);

    az_list = linspace(0, 2*pi, n_shells + 1);
    for si = 1:n_shells
        az = az_list(si);
        P_mag = [r_sh .* sin(th) * cos(az); ...
                 r_sh .* sin(th) * sin(az); ...
                 r_sh .* cos(th)];
        P_ecef = R_tilt * P_mag;
        i0 = (si - 1) * (n_p + 1) + 1;
        i1 = i0 + n_p - 1;
        dip.x(i0:i1) = P_ecef(1, :);
        dip.y(i0:i1) = P_ecef(2, :);
        dip.z(i0:i1) = P_ecef(3, :);
    end
end

function umb = build_umbra_cylinder(R_E, s_eci, len_re)
% Build 3D cylindrical Earth umbra shadow from terminator plane to -len_re*R_E*s_eci.
    if abs(s_eci(3)) < 0.9
        ref_v = [0; 0; 1];
    else
        ref_v = [1; 0; 0];
    end
    u1 = cross(s_eci, ref_v); u1 = u1 / norm(u1);
    u2 = cross(s_eci, u1);

    n_ax = 10;
    n_th = 49;
    z_ax = linspace(0, -len_re * R_E, n_ax)';
    th   = linspace(0, 2*pi, n_th);
    r_u  = 1.004 * R_E;

    X = zeros(n_ax, n_th);
    Y = zeros(n_ax, n_th);
    Z = zeros(n_ax, n_th);
    cx = r_u * (u1(1) * cos(th) + u2(1) * sin(th));
    cy = r_u * (u1(2) * cos(th) + u2(2) * sin(th));
    cz = r_u * (u1(3) * cos(th) + u2(3) * sin(th));

    for ai = 1:n_ax
        X(ai, :) = z_ax(ai) * s_eci(1) + cx;
        Y(ai, :) = z_ax(ai) * s_eci(2) + cy;
        Z(ai, :) = z_ax(ai) * s_eci(3) + cz;
    end

    umb.X = X;
    umb.Y = Y;
    umb.Z = Z;

    % Far shadow endcap outline ring
    umb.ring_x = X(end, :);
    umb.ring_y = Y(end, :);
    umb.ring_z = Z(end, :);

    % 6 subtle longitudinal shadow boundary rays
    ray_idx = round(linspace(1, n_th - 1, 6));
    umb.rays_x = nan(1, 3 * numel(ray_idx));
    umb.rays_y = nan(1, 3 * numel(ray_idx));
    umb.rays_z = nan(1, 3 * numel(ray_idx));
    for ri = 1:numel(ray_idx)
        ci = ray_idx(ri);
        k0 = 3*(ri - 1) + 1;
        umb.rays_x(k0:k0+1) = [X(1, ci), X(end, ci)];
        umb.rays_y(k0:k0+1) = [Y(1, ci), Y(end, ci)];
        umb.rays_z(k0:k0+1) = [Z(1, ci), Z(end, ci)];
    end
end

function [P_dim, P_bri] = build_skybox_stars(lim_val, n_dim, n_bri, seed_val)
% Generate 3D starfield projected onto inner skybox (strictly inside axes limits).
    rs   = RandStream('mt19937ar', 'Seed', seed_val);
    n_tot = n_dim + n_bri;
    U = randn(rs, n_tot, 3);
    U_max = max(abs(U), [], 2);
    U_max(U_max < 1e-9) = 1;
    P = (0.98 * lim_val) * (U ./ U_max);
    P_dim = P(1:n_dim, :);
    P_bri = P(n_dim+1:end, :);
end

function [ring, coneV, coneF] = compute_footprint(r_sat, u_r, R_E, alpha_rad, n_pts)
% Compute curved Earth-surface ground swath ring & nadir sensor cone vertices.
    if abs(u_r(3)) < 0.9
        ref_v = [0; 0; 1];
    else
        ref_v = [1; 0; 0];
    end
    e1 = cross(u_r, ref_v); e1 = e1 / norm(e1);
    e2 = cross(u_r, e1);

    phi = linspace(0, 2*pi, n_pts + 1);
    ca  = cos(alpha_rad);
    sa  = sin(alpha_rad);
    ring = (1.008 * R_E) * (ca * u_r + sa * (e1 * cos(phi) + e2 * sin(phi)));

    coneV = [r_sat'; ring(:, 1:n_pts)'];
    coneF = zeros(n_pts, 3);
    for idx = 1:n_pts
        nxt = mod(idx, n_pts) + 1;
        coneF(idx, :) = [1, 1 + idx, 1 + nxt];
    end
end

function intervals = find_eclipse_intervals(t, in_eclipse)
% Extract contiguous [t_start, t_end] eclipse intervals for telemetry shading.
    e = logical(in_eclipse(:)');
    de = diff([false, e, false]);
    i_starts = find(de == 1);
    i_ends   = find(de == -1) - 1;
    n_int = numel(i_starts);
    intervals = zeros(n_int, 2);
    for idx = 1:n_int
        intervals(idx, 1) = t(i_starts(idx));
        intervals(idx, 2) = t(i_ends(idx));
    end
end

function draw_eclipse_patches(ax, intervals, y_lims)
% Shade eclipse windows on a 2D telemetry axis.
    for idx = 1:size(intervals, 1)
        x0 = intervals(idx, 1);
        x1 = intervals(idx, 2);
        patch(ax, [x0, x1, x1, x0], [y_lims(1), y_lims(1), y_lims(2), y_lims(2)], ...
            [0.18, 0.28, 0.62], 'FaceAlpha', 0.30, 'EdgeColor', 'none', ...
            'HandleVisibility', 'off');
    end
end

function im = downsample_if_retina(im)
% Downsample HiDPI/Retina 2x captures (>1600 px wide) via 2x2 antialiased average.
    if size(im, 2) > 1600
        h2 = 2 * floor(size(im, 1) / 2);
        w2 = 2 * floor(size(im, 2) / 2);
        im_d = uint16(im(1:2:h2, 1:2:w2, :)) + uint16(im(2:2:h2, 1:2:w2, :)) + ...
               uint16(im(1:2:h2, 2:2:w2, :)) + uint16(im(2:2:h2, 2:2:w2, :));
        im = uint8((im_d + 2) / 4);
    end
end

function close_video_safe(vw)
% Safely close an open VideoWriter handle during normal exit or error cleanup.
    try
        if ~isempty(vw) && isvalid(vw)
            close(vw);
        end
    catch
    end
end

function im_out = match_frame_size(im_in, H0, W0, bg_u8)
% Ensure captured frame matches (H0 x W0 x 3) without Image Processing Toolbox.
    [H, W, C] = size(im_in);
    if H == H0 && W == W0
        im_out = im_in;
        return;
    end
    im_out = zeros(H0, W0, C, 'uint8');
    for c = 1:min(C, numel(bg_u8))
        im_out(:, :, c) = bg_u8(c);
    end
    h_copy = min(H, H0);
    w_copy = min(W, W0);
    im_out(1:h_copy, 1:w_copy, :) = im_in(1:h_copy, 1:w_copy, :);
end
