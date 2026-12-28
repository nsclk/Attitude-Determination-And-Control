function fig_files = adcs_plot_suite(cfg, p1, p4, p5, env, st, mekf, fdi, ctrl, open_windows)
% ADCS_PLOT_SUITE Generates 5 publication-quality PNG figures (200 DPI)
% summarizing the Full CubeSat ADCS Engineering Suite:
%   1) adcs_01_space_environment.png          (IGRF-13 vs Dipole, Disturbances, Ground Track)
%   2) adcs_02_attitude_estimation_comparison.png (TRIAD, QUEST, 9-State MEKF + Eclipse)
%   3) adcs_03_mekf_online_calibration.png    (Online Mag & Gyro Bias + 3-Sigma Envelopes)
%   4) adcs_04_fdi_fault_tolerant.png         (Faults, NIS, Detection Timeline, Naive vs FT)
%   5) adcs_05_active_control.png             (B-Dot Detumble, Nadir Slew, MTQ & RW)
%
% Inputs:
%   cfg, p1, p4, p5, env, st, mekf, fdi, ctrl - Simulation structs
%   open_windows - Logical flag to keep figures visible in MATLAB (default: true)
%
% Output:
%   fig_files - Struct with cell array fig_files.pngs (1x5 full PNG paths)

    if nargin < 10 || isempty(open_windows)
        open_windows = true;
    end

    if ~exist(cfg.adcs_fig_dir, 'dir')
        mkdir(cfg.adcs_fig_dir);
    end

    vis_mode = 'off';
    if open_windows
        vis_mode = 'on';
    end

    % Publication-grade colorblind-friendly palette
    pal.blue   = [0.00, 0.45, 0.74];
    pal.orange = [0.85, 0.33, 0.10];
    pal.green  = [0.13, 0.55, 0.32];
    pal.purple = [0.49, 0.18, 0.56];
    pal.red    = [0.80, 0.12, 0.16];
    pal.gold   = [0.90, 0.60, 0.05];
    pal.navy   = [0.10, 0.22, 0.48];
    pal.cyan   = [0.00, 0.62, 0.78];
    pal.gray   = [0.25, 0.25, 0.25];
    pal.coral  = [0.88, 0.50, 0.45];
    pal.ecl    = [0.83, 0.86, 0.91];
    pal.fault  = [0.98, 0.83, 0.83];
    pal.phaseA = [0.99, 0.95, 0.88];
    pal.phaseB = [0.91, 0.96, 1.00];

    fig_files = struct();
    fig_files.pngs = cell(1, 5);

    t = env.t;

    %% =====================================================================
    %  FIGURE 1: Space Environment, IGRF-13 & Disturbance Torques (2x2)
    %  =====================================================================
    f1 = figure('Name', 'ADCS 1: Space Environment & Disturbance Torques', ...
                'Color', 'w', 'Position', [40, 60, 1360, 820], 'Visible', vis_mode);
    tl1 = tiledlayout(f1, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl1, sprintf('ADCS 1: LEO Space Environment, IGRF-13 Field & Disturbance Torques (h = %.0f km, i = %.1f^\\circ)', ...
        cfg.base.alt_km, cfg.base.inc_deg), 'FontWeight', 'bold', 'FontSize', 13.5);

    % --- Tile (1): |B| Magnitude: IGRF-13 vs Problem 4 Tilted Dipole ---
    ax11 = nexttile(tl1);
    B_dip_mag_uT = p4.H_mag * cfg.base.T_to_uT;
    plot(ax11, t, env.B_orb_igrf_mag_uT, 'Color', pal.blue, 'LineWidth', 1.7, ...
        'DisplayName', sprintf('IGRF-13 (%.1f)', cfg.igrf_year));
    hold(ax11, 'on');
    plot(ax11, t, B_dip_mag_uT, '--', 'Color', pal.orange, 'LineWidth', 1.5, ...
        'DisplayName', 'Problem 4 Tilted Dipole');
    hold(ax11, 'off');
    style_axes(ax11, [t(1), t(end)]);
    xlabel(ax11, 'Time [s]', 'FontSize', 11);
    ylabel(ax11, '|B| [\muT]', 'FontSize', 11);
    title(ax11, 'Geomagnetic Field Magnitude: IGRF-13 vs Tilted Dipole', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax11, 'Location', 'northeast', 'Box', 'on');
    max_dB = max(abs(env.B_orb_igrf_mag_uT - B_dip_mag_uT));
    add_info_box(ax11, 0.025, 0.95, sprintf('RMSE = %.2f \\muT\nMax |\\DeltaB| = %.2f \\muT\nDipole B_0 = %.1f \\muT', ...
        env.igrf_mag_rmse_uT, max_dB, p4.B0 * cfg.base.T_to_uT), 'left', 'top');

    % --- Tile (2): Angular Discrepancy between IGRF-13 and Dipole ---
    ax12 = nexttile(tl1);
    mean_ang = mean(env.igrf_dip_ang_deg);
    max_ang  = max(env.igrf_dip_ang_deg);
    plot(ax12, t, env.igrf_dip_ang_deg, 'Color', pal.purple, 'LineWidth', 1.6, ...
        'DisplayName', 'Direction Discrepancy');
    hold(ax12, 'on');
    yline(ax12, mean_ang, '--', 'Color', pal.gray, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('Orbit Mean (%.2f^\\circ)', mean_ang));
    hold(ax12, 'off');
    style_axes(ax12, [t(1), t(end)]);
    ylim(ax12, [0, max(1.18 * max_ang, 1.0)]);
    xlabel(ax12, 'Time [s]', 'FontSize', 11);
    ylabel(ax12, 'Angular Difference [deg]', 'FontSize', 11);
    title(ax12, 'IGRF-13 vs Problem 4 Tilted Dipole Vector Angle Discrepancy', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax12, 'Location', 'northeast', 'Box', 'on');
    add_info_box(ax12, 0.45, 0.94, sprintf('Mean = %.2f^\\circ\nMax  = %.2f^\\circ', mean_ang, max_ang), 'center', 'top');

    % --- Tile (3): Environmental Disturbance Torques (semilogy) ---
    ax13 = nexttile(tl1);
    mag_gg   = sqrt(sum(env.T_gg.^2, 1));
    mag_aero = sqrt(sum(env.T_aero.^2, 1));
    mag_srp  = sqrt(sum(env.T_srp.^2, 1));
    mag_res  = sqrt(sum(env.T_res.^2, 1));
    mag_srp(env.in_eclipse) = NaN; % SRP is identically zero inside Earth's shadow

    floor_T = 1e-13;
    semilogy(ax13, t, clamp_log(mag_res,  floor_T), 'Color', pal.red,    'LineWidth', 1.5, 'DisplayName', 'Residual Magnetic Dipole');
    hold(ax13, 'on');
    semilogy(ax13, t, clamp_log(mag_aero, floor_T), 'Color', pal.blue,   'LineWidth', 1.4, 'DisplayName', 'Aerodynamic Drag');
    semilogy(ax13, t, clamp_log(mag_gg,   floor_T), 'Color', pal.green,  'LineWidth', 1.3, 'DisplayName', 'Gravity-Gradient');
    semilogy(ax13, t, clamp_log(mag_srp,  floor_T), 'Color', pal.gold,   'LineWidth', 1.5, 'DisplayName', 'Solar Radiation Pressure (SRP)');
    semilogy(ax13, [t(1), t(end)], [cfg.base.NT, cfg.base.NT], 'k--',    'LineWidth', 1.4, ...
        'DisplayName', sprintf('Problem 1 Constant N_T (%.1e N\\cdotm)', cfg.base.NT));

    all_T = [mag_res, mag_aero, mag_gg, mag_srp(~isnan(mag_srp)), cfg.base.NT];
    pos_T = all_T(all_T > 1e-13);
    y_lo_T = max(1e-12, 10^floor(log10(min(pos_T))) * 0.5);
    y_hi_T = 10^ceil(log10(max(pos_T))) * 2.5;
    ylim(ax13, [y_lo_T, y_hi_T]);
    shade_intervals(ax13, t, env.in_eclipse, pal.ecl, 0.55, 'Earth Eclipse (SRP = 0)');
    hold(ax13, 'off');
    style_axes(ax13, [t(1), t(end)]);
    xlabel(ax13, 'Time [s]', 'FontSize', 11);
    ylabel(ax13, 'Torque Magnitude [N\cdotm]', 'FontSize', 11);
    title(ax13, 'Realistic 1U CubeSat Disturbance Torques vs Problem 1 Baseline', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax13, 'Location', 'southwest', 'NumColumns', 2, 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (4): Orbit Illumination & Ground Track (lat vs lon) ---
    ax14 = nexttile(tl1);
    if isfield(env, 'lat_deg') && isfield(env, 'lon_deg')
        lat_deg = env.lat_deg;
        lon_deg = env.lon_deg;
    else
        r_norm = sqrt(sum(env.r_eci.^2, 1));
        lat_deg = rad2deg(asin(max(-1, min(1, env.r_eci(3,:) ./ r_norm))));
        lon_deg = rad2deg(atan2(env.r_eci(2,:), env.r_eci(1,:)));
    end

    [lon_sun, lat_sun] = mask_groundtrack(lon_deg, lat_deg, env.in_sunlight);
    [lon_ecl, lat_ecl] = mask_groundtrack(lon_deg, lat_deg, env.in_eclipse);

    plot(ax14, [-180, 180], [0, 0], ':', 'Color', [0.65, 0.65, 0.65], 'LineWidth', 0.9, 'HandleVisibility', 'off');
    hold(ax14, 'on');
    plot(ax14, lon_sun, lat_sun, '-', 'Color', pal.gold, 'LineWidth', 2.5, 'DisplayName', 'Sunlit Orbit');
    plot(ax14, lon_ecl, lat_ecl, '-', 'Color', pal.navy, 'LineWidth', 2.9, 'DisplayName', 'Earth Eclipse');
    plot(ax14, lon_deg(1),   lat_deg(1),   '^', 'MarkerSize', 8, 'MarkerFaceColor', pal.green, ...
        'MarkerEdgeColor', 'k', 'LineWidth', 0.8, 'DisplayName', 'Start (t = 0 s)');
    plot(ax14, lon_deg(end), lat_deg(end), 's', 'MarkerSize', 7, 'MarkerFaceColor', pal.red, ...
        'MarkerEdgeColor', 'k', 'LineWidth', 0.8, 'DisplayName', sprintf('End (t = %.0f s)', t(end)));
    hold(ax14, 'off');
    style_axes(ax14, [-180, 180]);
    ylim(ax14, [-90, 90]);
    xticks(ax14, -180:60:180);
    yticks(ax14, -90:30:90);
    xlabel(ax14, 'Geodetic Longitude [deg]', 'FontSize', 11);
    ylabel(ax14, 'Geodetic Latitude [deg]', 'FontSize', 11);
    title(ax14, 'LEO Ground Track & Solar Illumination Profile', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax14, 'Location', 'southeast', 'FontSize', 8.8, 'Box', 'on');
    add_info_box(ax14, 0.025, 0.95, sprintf('Eclipse: %.1f min (%.1f%% of orbit)\nInclination: %.1f^\\circ', ...
        env.eclipse_duration / 60, 100 * mean(env.in_eclipse), cfg.base.inc_deg), 'left', 'top');

    png1 = fullfile(cfg.adcs_fig_dir, 'adcs_01_space_environment.png');
    exportgraphics(f1, png1, 'Resolution', 200);
    fig_files.pngs{1} = png1;
    if ~open_windows, close(f1); end

    %% =====================================================================
    %  FIGURE 2: Attitude Estimation Comparison — Static vs MEKF (2x1)
    %  =====================================================================
    f2 = figure('Name', 'ADCS 2: Attitude Estimation Comparison', ...
                'Color', 'w', 'Position', [70, 60, 1300, 780], 'Visible', vis_mode);
    tl2 = tiledlayout(f2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl2, 'ADCS 2: 3D Attitude Pointing Error — Static (TRIAD / QUEST) vs 9-State MEKF', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    % --- Tile (1): Full-Orbit Semilogy Error ---
    ax21 = nexttile(tl2);
    err_floor = 1e-2;
    semilogy(ax21, st.t,   clamp_log(st.err_triad_raw_deg, err_floor), 'Color', pal.coral,  'LineWidth', 0.85, ...
        'DisplayName', sprintf('TRIAD Raw Biased Mag (RMS = %.2f^\\circ)', st.triad_raw_rms_deg));
    hold(ax21, 'on');
    semilogy(ax21, st.t,   clamp_log(st.err_triad_deg,     err_floor), 'Color', pal.orange, 'LineWidth', 1.00, ...
        'DisplayName', sprintf('TRIAD Calibrated Mag (RMS = %.2f^\\circ)', st.triad_rms_deg));
    semilogy(ax21, st.t,   clamp_log(st.err_quest_deg,     err_floor), 'Color', pal.green,  'LineWidth', 1.15, ...
        'DisplayName', sprintf('QUEST Optimal Wahba (RMS = %.2f^\\circ)', st.quest_rms_deg));
    semilogy(ax21, mekf.t, clamp_log(mekf.err_att_deg,     err_floor), 'Color', pal.blue,   'LineWidth', 1.95, ...
        'DisplayName', sprintf('9-State MEKF (SS RMS = %.2f^\\circ | Ecl RMS = %.2f^\\circ)', ...
        mekf.rms_att_ss_deg, mekf.rms_att_ecl_deg));

    max_err_all = max([max(st.err_triad_raw_deg(~isnan(st.err_triad_raw_deg))), ...
                       max(mekf.err_att_deg(~isnan(mekf.err_att_deg))), 30]);
    y_hi_e = 10^ceil(log10(max_err_all * 1.4));
    ylim(ax21, [0.02, max(y_hi_e, 100)]);
    shade_intervals(ax21, t, env.in_eclipse, pal.ecl, 0.60, 'ECLIPSE: Sun Sensor Blind');
    hold(ax21, 'off');
    style_axes(ax21, [t(1), t(end)]);
    xlabel(ax21, 'Time [s]', 'FontSize', 11);
    ylabel(ax21, '3D Attitude Error [deg]', 'FontSize', 11);
    title(ax21, 'Full-Orbit Attitude Estimation Comparison (Log Scale)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax21, 'Location', 'southwest', 'NumColumns', 2, 'FontSize', 9, 'Box', 'on');

    % --- Tile (2): Zoomed Steady-State & Eclipse Transition (t = 600..5400 s) ---
    ax22 = nexttile(tl2);
    t_zoom_start = 600;
    plot(ax22, st.t,   st.err_triad_deg, 'Color', [0.92, 0.68, 0.50], 'LineWidth', 0.75, ...
        'DisplayName', 'TRIAD (Calibrated)');
    hold(ax22, 'on');
    plot(ax22, st.t,   st.err_quest_deg, 'Color', pal.green, 'LineWidth', 1.15, ...
        'DisplayName', 'QUEST (Optimal Wahba)');
    plot(ax22, mekf.t, mekf.err_att_deg, 'Color', pal.blue,  'LineWidth', 2.00, ...
        'DisplayName', '9-State MEKF (Continuous through Eclipse)');
    yline(ax22, 1.0, ':', 'Color', [0.40, 0.40, 0.40], 'LineWidth', 1.1, ...
        'DisplayName', '1.0^\circ Reference');
    ylim(ax22, [0, 5.0]);
    shade_intervals(ax22, t, env.in_eclipse, pal.ecl, 0.55, 'ECLIPSE: Sun Sensor Blind (MEKF Continuous)');
    hold(ax22, 'off');
    style_axes(ax22, [t_zoom_start, t(end)]);
    xlabel(ax22, 'Time [s]', 'FontSize', 11);
    ylabel(ax22, '3D Attitude Error [deg]', 'FontSize', 11);
    title(ax22, 'Steady-State & Eclipse Transition Zoom (t = 600 to 5400 s, Linear Scale)', ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax22, 'Location', 'northeast', 'FontSize', 9, 'Box', 'on');
    add_info_box(ax22, 0.46, 0.74, sprintf('Steady-State (t \\geq 600 s):\nMEKF Sun RMS: %.2f^\\circ\nMEKF Eclipse RMS: %.2f^\\circ\nQUEST Sun RMS: %.2f^\\circ', ...
        mekf.rms_att_sun_deg, mekf.rms_att_ecl_deg, st.quest_rms_deg), 'center', 'top');

    png2 = fullfile(cfg.adcs_fig_dir, 'adcs_02_attitude_estimation_comparison.png');
    exportgraphics(f2, png2, 'Resolution', 200);
    fig_files.pngs{2} = png2;
    if ~open_windows, close(f2); end

    %% =====================================================================
    %  FIGURE 3: MEKF Online Sensor Calibration & 3-Sigma Consistency (2x2)
    %  =====================================================================
    f3 = figure('Name', 'ADCS 3: MEKF Online Calibration & Covariance Consistency', ...
                'Color', 'w', 'Position', [55, 50, 1360, 820], 'Visible', vis_mode);
    tl3 = tiledlayout(f3, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl3, 'ADCS 3: 9-State MEKF Online Magnetometer/Gyro Calibration & 3\sigma Uncertainty Bounds', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    axis_cols  = {pal.blue, pal.orange, pal.green};
    axis_names = {'x', 'y', 'z'};
    b_true = cfg.base.b(:); % [3; 5; 6] uT

    % --- Tile (1): Online Magnetometer Bias Calibration bm_hat(t) ---
    ax31 = nexttile(tl3);
    hold(ax31, 'on');
    for j = 1:3
        plot(ax31, mekf.t, mekf.bm_hat(j, :), 'Color', axis_cols{j}, 'LineWidth', 1.7, ...
            'DisplayName', sprintf('b_{m,%s} Est (Final: %.2f \\muT)', axis_names{j}, mekf.final_bm_hat(j)));
    end
    for j = 1:3
        if j == 1
            plot(ax31, [t(1), t(end)], [b_true(j), b_true(j)], '--', 'Color', axis_cols{j} * 0.65, ...
                'LineWidth', 1.3, 'DisplayName', sprintf('True Problem 5 b_m = [%.0f, %.0f, %.0f] \\muT', ...
                b_true(1), b_true(2), b_true(3)));
        else
            plot(ax31, [t(1), t(end)], [b_true(j), b_true(j)], '--', 'Color', axis_cols{j} * 0.65, ...
                'LineWidth', 1.3, 'HandleVisibility', 'off');
        end
    end
    bm_min = min([min(mekf.bm_hat(:)), 0]) - 0.8;
    bm_max = max([max(mekf.bm_hat(:)), max(b_true)]) + 1.2;
    ylim(ax31, [bm_min, bm_max]);
    shade_intervals(ax31, t, env.in_eclipse, pal.ecl, 0.40, '');
    hold(ax31, 'off');
    style_axes(ax31, [t(1), t(end)]);
    xlabel(ax31, 'Time [s]', 'FontSize', 11);
    ylabel(ax31, 'Magnetometer Bias [\muT]', 'FontSize', 11);
    title(ax31, 'Online Magnetometer Bias Convergence (Init [0, 0, 0] \muT)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax31, 'Location', 'southeast', 'FontSize', 8.8, 'Box', 'on');

    % --- Tile (2): Magnetometer Bias Error + +/-3*sigma_bm ---
    ax32 = nexttile(tl3);
    e_bm = mekf.bm_hat - b_true;
    hold(ax32, 'on');
    yline(ax32, 0, ':', 'Color', [0.5, 0.5, 0.5], 'LineWidth', 0.9, 'HandleVisibility', 'off');
    for j = 1:3
        plot(ax32, mekf.t, e_bm(j, :), 'Color', axis_cols{j}, 'LineWidth', 1.5, ...
            'DisplayName', sprintf('\\Deltab_{m,%s}', axis_names{j}));
        env_col = 0.55 * axis_cols{j} + 0.45 * [1, 1, 1];
        if j == 1
            plot(ax32, mekf.t,  3 * mekf.sigma_bm(j, :), '--', 'Color', env_col, 'LineWidth', 1.1, ...
                'DisplayName', '\pm3\sigma_{bm} Envelope');
        else
            plot(ax32, mekf.t,  3 * mekf.sigma_bm(j, :), '--', 'Color', env_col, 'LineWidth', 1.1, ...
                'HandleVisibility', 'off');
        end
        plot(ax32, mekf.t, -3 * mekf.sigma_bm(j, :), '--', 'Color', env_col, 'LineWidth', 1.1, ...
            'HandleVisibility', 'off');
    end
    yl_bm = max(8.0, min(14.0, 1.25 * max(abs(e_bm(:)))));
    ylim(ax32, [-yl_bm, yl_bm]);
    shade_intervals(ax32, t, env.in_eclipse, pal.ecl, 0.40, '');
    hold(ax32, 'off');
    style_axes(ax32, [t(1), t(end)]);
    xlabel(ax32, 'Time [s]', 'FontSize', 11);
    ylabel(ax32, 'Bias Estimation Error [\muT]', 'FontSize', 11);
    title(ax32, 'Magnetometer Bias Error & \pm3\sigma_{bm} Bounds', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax32, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.8, 'Box', 'on');
    final_bm_err = mekf.final_bm_hat(:) - b_true;
    add_info_box(ax32, 0.025, 0.08, sprintf('Final Err: [%.2f, %.2f, %.2f] \\muT', ...
        final_bm_err(1), final_bm_err(2), final_bm_err(3)), 'left', 'bottom');

    % --- Tile (3): Online MEMS Gyroscope Bias Tracking [deg/s] ---
    ax33 = nexttile(tl3);
    bg_hat_deg  = rad2deg(mekf.bg_hat);
    bg_true_deg = rad2deg(env.bg_true);
    hold(ax33, 'on');
    for j = 1:3
        plot(ax33, mekf.t, bg_hat_deg(j, :), 'Color', axis_cols{j}, 'LineWidth', 1.6, ...
            'DisplayName', sprintf('b_{g,%s} Est', axis_names{j}));
    end
    for j = 1:3
        if j == 1
            plot(ax33, env.t, bg_true_deg(j, :), '--', 'Color', axis_cols{j} * 0.60, 'LineWidth', 1.3, ...
                'DisplayName', 'True b_g(t)');
        else
            plot(ax33, env.t, bg_true_deg(j, :), '--', 'Color', axis_cols{j} * 0.60, 'LineWidth', 1.3, ...
                'HandleVisibility', 'off');
        end
    end
    bg_all = [bg_hat_deg(:); bg_true_deg(:)];
    bg_span = max(bg_all) - min(bg_all);
    ylim(ax33, [min(bg_all) - 0.15 * max(bg_span, 0.05), max(bg_all) + 0.18 * max(bg_span, 0.05)]);
    shade_intervals(ax33, t, env.in_eclipse, pal.ecl, 0.40, '');
    hold(ax33, 'off');
    style_axes(ax33, [t(1), t(end)]);
    xlabel(ax33, 'Time [s]', 'FontSize', 11);
    ylabel(ax33, 'Gyroscope Bias [deg/s]', 'FontSize', 11);
    title(ax33, 'Online MEMS Gyroscope Bias Calibration', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax33, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.8, 'Box', 'on');

    % --- Tile (4): 3-Axis Attitude Error Components + +/-3*sigma_att ---
    ax34 = nexttile(tl3);
    if isfield(mekf, 'err_euler_deg') && size(mekf.err_euler_deg, 1) == 3
        err3_deg = mekf.err_euler_deg;
    else
        err3_deg = compute_euler_err_fallback(p1, mekf.q_hat);
    end
    eul_labels = {'\Delta\phi (Roll)', '\Delta\theta (Pitch)', '\Delta\psi (Yaw)'};
    hold(ax34, 'on');
    yline(ax34, 0, ':', 'Color', [0.5, 0.5, 0.5], 'LineWidth', 0.9, 'HandleVisibility', 'off');
    for j = 1:3
        plot(ax34, mekf.t, err3_deg(j, :), 'Color', axis_cols{j}, 'LineWidth', 1.25, ...
            'DisplayName', eul_labels{j});
        env_col = 0.55 * axis_cols{j} + 0.45 * [1, 1, 1];
        if j == 1
            plot(ax34, mekf.t,  3 * mekf.sigma_att_deg(j, :), '--', 'Color', env_col, 'LineWidth', 1.05, ...
                'DisplayName', '\pm3\sigma_{att} Envelope');
        else
            plot(ax34, mekf.t,  3 * mekf.sigma_att_deg(j, :), '--', 'Color', env_col, 'LineWidth', 1.05, ...
                'HandleVisibility', 'off');
        end
        plot(ax34, mekf.t, -3 * mekf.sigma_att_deg(j, :), '--', 'Color', env_col, 'LineWidth', 1.05, ...
            'HandleVisibility', 'off');
    end
    ss_mask = mekf.t >= 300;
    sig3_ss = 3 * mekf.sigma_att_deg(:, ss_mask);
    err_ss  = abs(err3_deg(:, ss_mask));
    yl_att  = max(4.0, min(12.0, 1.35 * max([max(sig3_ss(:)), max(err_ss(:))])));
    ylim(ax34, [-yl_att, yl_att]);
    shade_intervals(ax34, t, env.in_eclipse, pal.ecl, 0.45, 'Eclipse');
    hold(ax34, 'off');
    style_axes(ax34, [t(1), t(end)]);
    xlabel(ax34, 'Time [s]', 'FontSize', 11);
    ylabel(ax34, '3-Axis Attitude Error [deg]', 'FontSize', 11);
    title(ax34, '3-Axis Attitude Error Components & \pm3\sigma_{att} Consistency', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax34, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5, 'Box', 'on');

    png3 = fullfile(cfg.adcs_fig_dir, 'adcs_03_mekf_online_calibration.png');
    exportgraphics(f3, png3, 'Resolution', 200);
    fig_files.pngs{3} = png3;
    if ~open_windows, close(f3); end

    %% =====================================================================
    %  FIGURE 4: Fault Detection, Isolation & Fault-Tolerant MEKF (3x1)
    %  =====================================================================
    f4 = figure('Name', 'ADCS 4: FDI & Fault-Tolerant MEKF', ...
                'Color', 'w', 'Position', [80, 40, 1320, 880], 'Visible', vis_mode);
    tl4 = tiledlayout(f4, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl4, 'ADCS 4: Magnetometer Fault Detection, Isolation (FDI) & Fault-Tolerant MEKF', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    fault_wins = {cfg.fault1_window, cfg.fault2_window, cfg.fault3_window};
    fault_axes = [cfg.fault1_axis,   cfg.fault2_axis,   cfg.fault3_axis];
    fault_lbls = {sprintf('F1: X Bias Jump (+%.0f \\muT)', cfg.fault1_mag_uT), ...
                  'F2: Y Stuck (Eclipse)', ...
                  sprintf('F3: Z Noise Spike (\\sigma=%.0f \\muT)', cfg.fault3_std_uT)};

    % --- Tile (1): Corrupted Magnetometer Measurements Bm_faulty ---
    ax41 = nexttile(tl4);
    hold(ax41, 'on');
    for j = 1:3
        plot(ax41, fdi.t, fdi.Bm_faulty(j, :), 'Color', axis_cols{j}, 'LineWidth', 0.85, ...
            'DisplayName', sprintf('B_{m,%s} (Faulty Telemetry)', axis_names{j}));
    end
    % Overlay healthy nominal Problem 5 measurements inside each fault window for contrast
    for fw = 1:3
        w = fault_wins{fw};
        ax_i = fault_axes(fw);
        idx_w = (fdi.t >= w(1)) & (fdi.t <= w(2));
        if fw == 1
            plot(ax41, fdi.t(idx_w), p5.Bm_p(ax_i, idx_w), 'k:', 'LineWidth', 1.2, ...
                'DisplayName', 'Nominal Healthy B_m (Ref)');
        else
            plot(ax41, fdi.t(idx_w), p5.Bm_p(ax_i, idx_w), 'k:', 'LineWidth', 1.2, ...
                'HandleVisibility', 'off');
        end
    end
    bm_f_min = min(fdi.Bm_faulty(:));
    bm_f_max = max(fdi.Bm_faulty(:));
    bm_f_rng = max(bm_f_max - bm_f_min, 10);
    ylim(ax41, [bm_f_min - 0.08 * bm_f_rng, bm_f_max + 0.20 * bm_f_rng]);
    shade_fault_windows(ax41, fault_wins, fault_lbls, pal.fault, 0.55, true);
    hold(ax41, 'off');
    style_axes(ax41, [fdi.t(1), fdi.t(end)]);
    xlabel(ax41, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax41, 'Measured B_m [\muT]', 'FontSize', 10.5);
    title(ax41, 'Corrupted 3-Axis Magnetometer Measurements with Injected Fault Windows', ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax41, 'Location', 'southwest', 'NumColumns', 4, 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (2): Chi-Square NIS (semilogy) + Fault Detection Timeline ---
    ax42 = nexttile(tl4);
    nis_floor = 0.08;
    semilogy(ax42, fdi.t, clamp_log(fdi.nis_naive, nis_floor), 'Color', pal.red,  'LineWidth', 1.05, ...
        'DisplayName', 'Naive MEKF NIS');
    hold(ax42, 'on');
    semilogy(ax42, fdi.t, clamp_log(fdi.nis_ft,    nis_floor), 'Color', pal.blue, 'LineWidth', 1.25, ...
        'DisplayName', 'FDI-MEKF NIS');
    semilogy(ax42, [fdi.t(1), fdi.t(end)], [fdi.chi2_thresh, fdi.chi2_thresh], 'k--', 'LineWidth', 1.5, ...
        'DisplayName', sprintf('\\chi^2_{0.999, 3} Threshold (%.2f)', fdi.chi2_thresh));

    % True vs Detected fault status timeline tracks along bottom band
    true_any = any(fdi.true_fault_mask, 1);
    det_any  = any(fdi.detected_fault_mask, 1);
    y_track_true = 0.036;
    y_track_det  = 0.017;
    if any(true_any)
        semilogy(ax42, fdi.t(true_any), y_track_true * ones(1, sum(true_any)), '.', ...
            'Color', pal.gray, 'MarkerSize', 7, 'DisplayName', 'True Fault Window');
    else
        semilogy(ax42, NaN, NaN, '.', 'Color', pal.gray, 'MarkerSize', 7, 'DisplayName', 'True Fault Window');
    end
    if any(det_any)
        semilogy(ax42, fdi.t(det_any), y_track_det * ones(1, sum(det_any)), '.', ...
            'Color', pal.green, 'MarkerSize', 7, 'DisplayName', 'FDI Detected Fault');
    else
        semilogy(ax42, NaN, NaN, '.', 'Color', pal.green, 'MarkerSize', 7, 'DisplayName', 'FDI Detected Fault');
    end

    nis_max = max([max(fdi.nis_naive(~isnan(fdi.nis_naive))), ...
                   max(fdi.nis_ft(~isnan(fdi.nis_ft))), 500]);
    y_hi_nis = max(1e4, 10^ceil(log10(nis_max * 2.5)));
    ylim(ax42, [0.01, y_hi_nis]);
    shade_fault_windows(ax42, fault_wins, fault_lbls, pal.fault, 0.40, false);
    hold(ax42, 'off');
    style_axes(ax42, [fdi.t(1), fdi.t(end)]);
    xlabel(ax42, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax42, 'NIS (3-DoF) [-]', 'FontSize', 10.5);
    title(ax42, 'Normalized Innovation Squared (NIS) & Real-Time Fault Detection Timeline', ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax42, 'Location', 'northeast', 'NumColumns', 3, 'FontSize', 8.5, 'Box', 'on');
    add_info_box(ax42, 0.012, 0.94, sprintf('TPR: %.1f%% | FPR: %.2f%% | Isolation Acc: %.1f%%\nDetect Delays: [%.1f, %.1f, %.1f] s', ...
        fdi.tpr_pct, fdi.fpr_pct, fdi.isolation_acc_pct, ...
        fdi.detect_delays_s(1), fdi.detect_delays_s(2), fdi.detect_delays_s(3)), 'left', 'top');

    % --- Tile (3): 3D Pointing Error: Naive MEKF vs Fault-Tolerant FDI-MEKF ---
    ax43 = nexttile(tl4);
    semilogy(ax43, fdi.t, clamp_log(fdi.err_naive_deg, 1e-2), 'Color', pal.red,  'LineWidth', 1.6, ...
        'DisplayName', sprintf('Naive MEKF (Fault-Window RMS = %.2f^\\circ)', fdi.naive_rms_fault_deg));
    hold(ax43, 'on');
    semilogy(ax43, fdi.t, clamp_log(fdi.err_ft_deg,    1e-2), 'Color', pal.blue, 'LineWidth', 1.9, ...
        'DisplayName', sprintf('Fault-Tolerant FDI-MEKF (Fault-Window RMS = %.2f^\\circ)', fdi.ft_rms_fault_deg));
    max_fdi_err = max([max(fdi.err_naive_deg(~isnan(fdi.err_naive_deg))), ...
                       max(fdi.err_ft_deg(~isnan(fdi.err_ft_deg))), 30]);
    ylim(ax43, [0.05, max(50, 10^ceil(log10(max_fdi_err * 1.4)))]);
    shade_fault_windows(ax43, fault_wins, fault_lbls, pal.fault, 0.45, false);
    hold(ax43, 'off');
    style_axes(ax43, [fdi.t(1), fdi.t(end)]);
    xlabel(ax43, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax43, '3D Pointing Error [deg]', 'FontSize', 10.5);
    title(ax43, '3D Attitude Pointing Accuracy: Naive MEKF vs Fault-Tolerant FDI-MEKF', ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax43, 'Location', 'southwest', 'FontSize', 9, 'Box', 'on');
    imp_ratio = fdi.naive_rms_fault_deg / max(fdi.ft_rms_fault_deg, 1e-6);
    add_info_box(ax43, 0.988, 0.94, sprintf('Fault-Window RMS Reduction: %.1fx\nNaive: %.2f^\\circ  \\rightarrow  FDI-MEKF: %.2f^\\circ', ...
        imp_ratio, fdi.naive_rms_fault_deg, fdi.ft_rms_fault_deg), 'right', 'top');

    png4 = fullfile(cfg.adcs_fig_dir, 'adcs_04_fdi_fault_tolerant.png');
    exportgraphics(f4, png4, 'Resolution', 200);
    fig_files.pngs{4} = png4;
    if ~open_windows, close(f4); end

    %% =====================================================================
    %  FIGURE 5: Closed-Loop Active Control — B-Dot + Nadir Pointing (2x2)
    %  =====================================================================
    f5 = figure('Name', 'ADCS 5: Active Control — B-Dot Detumbling & Nadir Pointing', ...
                'Color', 'w', 'Position', [50, 50, 1360, 820], 'Visible', vis_mode);
    tl5 = tiledlayout(f5, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl5, 'ADCS 5: Autonomous Closed-Loop Control — B-Dot Detumbling & RW/MTQ Nadir Pointing', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    tc   = ctrl.t;
    t_sw = cfg.ctrl_t_switch;
    w0_deg_s = rad2deg(cfg.base.w0);

    % --- Tile (1): Angular Velocity Norm ||w|| [deg/s] ---
    ax51 = nexttile(tl5);
    semilogy(ax51, tc, clamp_log(ctrl.w_norm_deg_s, 1e-3), 'Color', pal.blue, 'LineWidth', 1.8, ...
        'DisplayName', '||\omega_{bi}|| [deg/s]');
    hold(ax51, 'on');
    semilogy(ax51, [tc(1), tc(end)], [w0_deg_s, w0_deg_s], '--', 'Color', pal.green, 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Orbital Pitch Rate \\omega_0 (%.3f deg/s)', w0_deg_s));
    max_w = max(ctrl.w_norm_deg_s);
    ylim(ax51, [1e-2, max(20, 10^ceil(log10(max_w * 2.0)))]);
    shade_phase_regions(ax51, tc, t_sw, pal.phaseA, pal.phaseB, true);
    xline(ax51, t_sw, 'k--', 'LineWidth', 1.4, 'HandleVisibility', 'off');
    hold(ax51, 'off');
    style_axes(ax51, [tc(1), tc(end)]);
    xlabel(ax51, 'Time [s]', 'FontSize', 11);
    ylabel(ax51, 'Angular Rate Norm ||\omega|| [deg/s]', 'FontSize', 11);
    title(ax51, 'Body Angular Rate: Phase A B-Dot \rightarrow Phase B Nadir', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax51, 'Location', 'southwest', 'FontSize', 8.8, 'Box', 'on');
    add_info_box(ax51, 0.98, 0.80, sprintf('Initial: %.2f deg/s\nEnd of B-Dot: %.3f deg/s', ...
        ctrl.w_norm_deg_s(1), ctrl.detumble_final_rate_deg_s), 'right', 'top');

    % --- Tile (2): Nadir Pointing Error [deg] + Phase B Euler Inset ---
    ax52 = nexttile(tl5);
    semilogy(ax52, tc, clamp_log(ctrl.pointing_err_deg, 1e-4), 'Color', pal.purple, 'LineWidth', 1.7, ...
        'DisplayName', '3D Nadir Pointing Error');
    hold(ax52, 'on');
    semilogy(ax52, [tc(1), tc(end)], [0.1, 0.1], '--', 'Color', pal.green, 'LineWidth', 1.3, ...
        'DisplayName', '0.1^\circ Precision Target');
    ylim(ax52, [1e-3, 400]);
    shade_phase_regions(ax52, tc, t_sw, pal.phaseA, pal.phaseB, false);
    xline(ax52, t_sw, 'k--', 'LineWidth', 1.4, 'HandleVisibility', 'off');
    hold(ax52, 'off');
    style_axes(ax52, [tc(1), tc(end)]);
    xlabel(ax52, 'Time [s]', 'FontSize', 11);
    ylabel(ax52, 'Nadir Pointing Error [deg]', 'FontSize', 11);
    title(ax52, 'Nadir Pointing Convergence & Phase B 3-Axis Euler Slew', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax52, 'Location', 'southwest', 'FontSize', 8.8, 'Box', 'on');
    add_info_box(ax52, 0.02, 0.48, sprintf('Settling (<1^\\circ): %.1f s\nSS RMS Error: %.4f^\\circ', ...
        ctrl.nadir_settling_time_s, ctrl.nadir_ss_err_deg), 'left', 'bottom');

    % --- Tile (3): Magnetorquer Dipole Commands m_x, m_y, m_z [A*m^2] ---
    ax53 = nexttile(tl5);
    hold(ax53, 'on');
    for j = 1:3
        plot(ax53, tc, ctrl.m_mtq(j, :), 'Color', axis_cols{j}, 'LineWidth', 1.3, ...
            'DisplayName', sprintf('m_%s [A\\cdotm^2]', axis_names{j}));
    end
    yline(ax53,  cfg.mtq_m_max, 'r--', 'LineWidth', 1.3, ...
        'DisplayName', sprintf('\\pmm_{max} (\\pm%.2f A\\cdotm^2)', cfg.mtq_m_max));
    yline(ax53, -cfg.mtq_m_max, 'r--', 'LineWidth', 1.3, 'HandleVisibility', 'off');
    ylim(ax53, [-1.25 * cfg.mtq_m_max, 1.25 * cfg.mtq_m_max]);
    shade_phase_regions(ax53, tc, t_sw, pal.phaseA, pal.phaseB, false);
    xline(ax53, t_sw, 'k--', 'LineWidth', 1.4, 'HandleVisibility', 'off');
    hold(ax53, 'off');
    style_axes(ax53, [tc(1), tc(end)]);
    xlabel(ax53, 'Time [s]', 'FontSize', 11);
    ylabel(ax53, 'MTQ Dipole Moment [A\cdotm^2]', 'FontSize', 11);
    title(ax53, '3-Axis Magnetorquer Commands (B-Dot & RW Momentum Dumping)', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax53, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (4): 3-Axis Reaction Wheel Angular Momentum h_rw [mN*m*s] ---
    ax54 = nexttile(tl5);
    h_mNms     = ctrl.h_rw * 1e3;
    h_max_mNms = cfg.rw_h_max * 1e3;
    max_h      = max(abs(h_mNms(:)));
    hold(ax54, 'on');
    for j = 1:3
        plot(ax54, tc, h_mNms(j, :), 'Color', axis_cols{j}, 'LineWidth', 1.45, ...
            'DisplayName', sprintf('h_{rw,%s}', axis_names{j}));
    end
    if max_h >= 0.25 * h_max_mNms
        yline(ax54,  h_max_mNms, 'r--', 'LineWidth', 1.3, ...
            'DisplayName', sprintf('\\pmh_{max} (\\pm%.1f mN\\cdotm\\cdots)', h_max_mNms));
        yline(ax54, -h_max_mNms, 'r--', 'LineWidth', 1.3, 'HandleVisibility', 'off');
        ylim(ax54, [-1.18 * h_max_mNms, 1.18 * h_max_mNms]);
    else
        y_lim_h = max(1.45 * max_h, 0.12);
        ylim(ax54, [-y_lim_h, y_lim_h]);
    end
    shade_phase_regions(ax54, tc, t_sw, pal.phaseA, pal.phaseB, false);
    xline(ax54, t_sw, 'k--', 'LineWidth', 1.4, 'HandleVisibility', 'off');
    hold(ax54, 'off');
    style_axes(ax54, [tc(1), tc(end)]);
    xlabel(ax54, 'Time [s]', 'FontSize', 11);
    ylabel(ax54, 'RW Momentum h_{rw} [mN\cdotm\cdots]', 'FontSize', 11);
    title(ax54, '3-Axis Reaction Wheel Momentum & Continuous Desaturation', 'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax54, 'Location', 'northwest', 'NumColumns', 2, 'FontSize', 8.5, 'Box', 'on');
    add_info_box(ax54, 0.98, 0.06, sprintf('Peak |h_{rw}| = %.3f mN\\cdotm\\cdots\nLimit = \\pm%.1f mN\\cdotm\\cdots (%.1f%% used)', ...
        max_h, h_max_mNms, 100 * max_h / h_max_mNms), 'right', 'bottom');

    % --- Phase B Euler Angles Inset inside Tile (2) upper-right empty space ---
    drawnow;
    pos2 = ax52.Position;
    if numel(pos2) == 4 && pos2(3) > 0.1 && pos2(4) > 0.1
        inset_pos = [pos2(1) + 0.48 * pos2(3), ...
                     pos2(2) + 0.44 * pos2(4), ...
                     0.48 * pos2(3), ...
                     0.49 * pos2(4)];
    else
        inset_pos = [0.74, 0.72, 0.20, 0.18];
    end
    ax_in = axes(f5, 'Units', 'normalized', 'Position', inset_pos, 'Color', 'w', 'Box', 'on');
    t_in_end = min(tc(end), t_sw + 250);
    idx_in   = (tc >= t_sw) & (tc <= t_in_end);
    hold(ax_in, 'on');
    yline(ax_in, 0, ':', 'Color', [0.55, 0.55, 0.55], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    plot(ax_in, tc(idx_in), ctrl.euler_deg(1, idx_in), 'Color', pal.blue,   'LineWidth', 1.25, 'DisplayName', '\phi');
    plot(ax_in, tc(idx_in), ctrl.euler_deg(2, idx_in), 'Color', pal.orange, 'LineWidth', 1.25, 'DisplayName', '\theta');
    plot(ax_in, tc(idx_in), ctrl.euler_deg(3, idx_in), 'Color', pal.green,  'LineWidth', 1.25, 'DisplayName', '\psi');
    hold(ax_in, 'off');
    grid(ax_in, 'on');
    xlim(ax_in, [t_sw, t_in_end]);
    set(ax_in, 'FontSize', 8.5, 'GridAlpha', 0.25);
    xlabel(ax_in, 'Phase B Time [s]', 'FontSize', 8.5);
    ylabel(ax_in, 'Euler [deg]', 'FontSize', 8.5);
    title(ax_in, 'Phase B Slew: \phi, \theta, \psi \rightarrow 0^\circ', 'FontSize', 9, 'FontWeight', 'bold');
    legend(ax_in, 'Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 8, 'Box', 'off');

    png5 = fullfile(cfg.adcs_fig_dir, 'adcs_05_active_control.png');
    exportgraphics(f5, png5, 'Resolution', 200);
    fig_files.pngs{5} = png5;
    if ~open_windows, close(f5); end

    fprintf('Saved %d ADCS engineering figures (200 DPI) under:\n  %s\n', ...
        numel(fig_files.pngs), cfg.adcs_fig_dir);
end

%% =========================================================================
%  LOCAL HELPER FUNCTIONS
%  =========================================================================

function y = clamp_log(x, floor_val)
% Clamp finite entries >= floor_val while preserving NaNs for semilogy plots.
    y = x;
    valid = ~isnan(x);
    y(valid) = max(x(valid), floor_val);
end

function style_axes(ax, x_limits)
% Apply consistent crisp engineering styling to an axes handle.
    grid(ax, 'on');
    box(ax, 'on');
    xlim(ax, x_limits);
    set(ax, 'FontSize', 10, 'GridAlpha', 0.25, 'MinorGridAlpha', 0.12, 'LineWidth', 0.8);
end

function add_info_box(ax, x_norm, y_norm, msg_str, h_align, v_align)
% Place a clean white annotation box using exact data coordinates derived
% from current xlim/ylim (avoids R2022b exportgraphics normalized-unit bug
% inside tiledlayout).
    xl = xlim(ax);
    yl = ylim(ax);
    if strcmp(get(ax, 'XScale'), 'log')
        x_data = 10^(log10(xl(1)) + x_norm * (log10(xl(2)) - log10(xl(1))));
    else
        x_data = xl(1) + x_norm * (xl(2) - xl(1));
    end
    if strcmp(get(ax, 'YScale'), 'log')
        y_data = 10^(log10(yl(1)) + y_norm * (log10(yl(2)) - log10(yl(1))));
    else
        y_data = yl(1) + y_norm * (yl(2) - yl(1));
    end
    text(ax, x_data, y_data, msg_str, ...
        'HorizontalAlignment', h_align, ...
        'VerticalAlignment', v_align, ...
        'FontSize', 8.8, ...
        'BackgroundColor', [1, 1, 1], ...
        'EdgeColor', [0.72, 0.72, 0.72], ...
        'Margin', 4, ...
        'Clipping', 'on');
end

function shade_intervals(ax, t, mask, color_rgb, face_alpha, label_str)
% Shade contiguous true intervals of logical mask spanning current ylim(ax).
    m = logical(mask(:)');
    if ~any(m)
        return;
    end
    edges  = diff([false, m, false]);
    starts = find(edges == 1);
    stops  = find(edges == -1) - 1;
    yl     = ylim(ax);
    is_log = strcmp(get(ax, 'YScale'), 'log');

    for k = 1:numel(starts)
        t1 = t(starts(k));
        t2 = t(stops(k));
        hp = patch(ax, [t1, t2, t2, t1], [yl(1), yl(1), yl(2), yl(2)], color_rgb, ...
            'EdgeColor', 'none', 'FaceAlpha', face_alpha, 'HandleVisibility', 'off');
        uistack(hp, 'bottom');
    end

    if ~isempty(label_str)
        % Place centered callout inside the longest shaded interval
        [~, best_k] = max(stops - starts);
        t_mid = 0.5 * (t(starts(best_k)) + t(stops(best_k)));
        if is_log
            y_pos = 10^(log10(yl(1)) + 0.88 * (log10(yl(2)) - log10(yl(1))));
        else
            y_pos = yl(1) + 0.90 * (yl(2) - yl(1));
        end
        text(ax, t_mid, y_pos, label_str, ...
            'HorizontalAlignment', 'center', ...
            'VerticalAlignment', 'top', ...
            'FontSize', 8.8, 'FontWeight', 'bold', ...
            'Color', [0.22, 0.25, 0.32], ...
            'BackgroundColor', [0.96, 0.97, 0.99], ...
            'EdgeColor', [0.72, 0.75, 0.80], ...
            'Margin', 3);
    end
end

function shade_fault_windows(ax, fault_wins, fault_lbls, color_rgb, face_alpha, show_labels)
% Shade the 3 FDI fault windows spanning current ylim(ax).
    yl     = ylim(ax);
    is_log = strcmp(get(ax, 'YScale'), 'log');
    for k = 1:numel(fault_wins)
        w = fault_wins{k};
        hp = patch(ax, [w(1), w(2), w(2), w(1)], [yl(1), yl(1), yl(2), yl(2)], color_rgb, ...
            'EdgeColor', [0.85, 0.55, 0.55], 'LineStyle', ':', 'LineWidth', 0.7, ...
            'FaceAlpha', face_alpha, 'HandleVisibility', 'off');
        uistack(hp, 'bottom');

        if show_labels
            t_mid = 0.5 * (w(1) + w(2));
            if is_log
                y_pos = 10^(log10(yl(1)) + 0.94 * (log10(yl(2)) - log10(yl(1))));
            else
                y_pos = yl(1) + 0.95 * (yl(2) - yl(1));
            end
            text(ax, t_mid, y_pos, fault_lbls{k}, ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
                'FontSize', 8.5, 'FontWeight', 'bold', ...
                'Color', [0.58, 0.08, 0.10], ...
                'BackgroundColor', [1, 0.96, 0.96], ...
                'EdgeColor', [0.85, 0.55, 0.55], ...
                'Margin', 2.5);
        end
    end
end

function shade_phase_regions(ax, t, t_sw, col_A, col_B, show_headers)
% Subtly tint Phase A (B-Dot) and Phase B (Nadir Pointing) regions.
    yl     = ylim(ax);
    is_log = strcmp(get(ax, 'YScale'), 'log');
    hpA = patch(ax, [t(1), t_sw, t_sw, t(1)], [yl(1), yl(1), yl(2), yl(2)], col_A, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.45, 'HandleVisibility', 'off');
    hpB = patch(ax, [t_sw, t(end), t(end), t_sw], [yl(1), yl(1), yl(2), yl(2)], col_B, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.40, 'HandleVisibility', 'off');
    uistack(hpB, 'bottom');
    uistack(hpA, 'bottom');

    if show_headers
        if is_log
            y_pos = 10^(log10(yl(1)) + 0.92 * (log10(yl(2)) - log10(yl(1))));
        else
            y_pos = yl(1) + 0.93 * (yl(2) - yl(1));
        end
        text(ax, 0.5 * (t(1) + t_sw), y_pos, 'Phase A: B-Dot Detumbling', ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
            'FontSize', 8.8, 'FontWeight', 'bold', 'Color', [0.52, 0.34, 0.05]);
        text(ax, t_sw + 0.35 * (t(end) - t_sw), y_pos, 'Phase B: Nadir Pointing', ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
            'FontSize', 8.8, 'FontWeight', 'bold', 'Color', [0.06, 0.30, 0.55]);
    end
end

function [lon_out, lat_out] = mask_groundtrack(lon_deg, lat_deg, mask)
% Mask ground-track points and break antimeridian (+/-180 deg) wrap jumps.
    lon_out = lon_deg;
    lat_out = lat_deg;
    lon_out(~mask) = NaN;
    lat_out(~mask) = NaN;
    jumps = find(abs(diff(lon_out)) > 180);
    if ~isempty(jumps)
        lon_out(jumps) = NaN;
        lat_out(jumps) = NaN;
    end
end

function err3_deg = compute_euler_err_fallback(p1, q_hat)
% Fallback 3-axis ZYX Euler error [deg] from scalar-first passive q_hat vs Problem 1.
    N = size(q_hat, 2);
    eul_hat = zeros(3, N);
    for k = 1:N
        q = q_hat(:, k);
        qn = norm(q);
        if qn > 0
            q = q / qn;
        end
        qs = q(1); qx = q(2); qy = q(3); qz = q(4);
        % Passive Orbit->Body DCM A(q) matching Problem 1 Rx(phi)*Ry(theta)*Rz(psi)
        A11 = qs^2 + qx^2 - qy^2 - qz^2;
        A12 = 2 * (qx*qy + qs*qz);
        A13 = 2 * (qx*qz - qs*qy);
        A23 = 2 * (qy*qz + qs*qx);
        A33 = qs^2 - qx^2 - qy^2 + qz^2;

        eul_hat(1, k) = atan2(A23, A33);
        eul_hat(2, k) = asin(max(-1, min(1, -A13)));
        eul_hat(3, k) = atan2(A12, A11);
    end
    eul_true = [p1.phi; p1.theta; p1.psi];
    diff_rad = atan2(sin(eul_hat - eul_true), cos(eul_hat - eul_true));
    err3_deg = rad2deg(diff_rad);
end
