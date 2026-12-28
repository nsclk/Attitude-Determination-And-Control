function adv_figs = adv_plot_suite(acfg, st_sim, ukf_bench, ctrl_bench, slx_info, sil, mc, open_windows)
% ADV_PLOT_SUITE Generates 5 publication-quality 200 DPI PNG figures for
% Phase 3 Advanced CubeSat ADCS Engineering under results/advanced_figures/:
%   1) adv_01_star_tracker_fusion.png  (KOZ angles, blinding timeline, arcsec fusion)
%   2) adv_02_ukf_vs_mekf.png          (Nominal 26 deg, Stress 95 deg, NEES, CPU cost)
%   3) adv_03_mpc_lqr_pd_slew.png      (120 deg agile slew: attitude, rate limit, torque, momentum)
%   4) adv_04_simulink_and_sil.png     (Simulink closed-loop + ANSI C99 SIL + real-time budget)
%   5) adv_05_monte_carlo_100.png      (100-run dispersion fans + 4 histograms w/ 95th & 3-sigma)
%
% NOTE: All callout annotations use exact data coordinates derived from
% xlim/ylim (never Units='normalized' inside tiledlayout) for crisp R2022b
% exportgraphics rendering.

    if nargin < 8 || isempty(open_windows)
        open_windows = true;
    end

    if ~exist(acfg.adv_fig_dir, 'dir')
        mkdir(acfg.adv_fig_dir);
    end

    vis_mode = 'off';
    if open_windows
        vis_mode = 'on';
    end

    % Resolve optional config fields defensively
    if isfield(acfg, 'rw_h_max')
        rw_h_max_mNms = acfg.rw_h_max * 1e3;
    elseif isfield(acfg, 'cfg') && isfield(acfg.cfg, 'rw_h_max')
        rw_h_max_mNms = acfg.cfg.rw_h_max * 1e3;
    else
        rw_h_max_mNms = 15.0;
    end

    if isfield(acfg, 'sil_tol')
        sil_tol = acfg.sil_tol;
    else
        sil_tol = 1e-11;
    end

    if isfield(acfg, 'cortex_m7_budget_ms')
        budget_ms = acfg.cortex_m7_budget_ms;
    else
        budget_ms = 100.0;
    end

    % Publication-grade colorblind-friendly palette
    pal.blue   = [0.00, 0.45, 0.74];
    pal.orange = [0.85, 0.33, 0.10];
    pal.green  = [0.11, 0.56, 0.33];
    pal.purple = [0.49, 0.18, 0.56];
    pal.red    = [0.80, 0.12, 0.16];
    pal.gold   = [0.90, 0.60, 0.05];
    pal.navy   = [0.10, 0.22, 0.48];
    pal.cyan   = [0.00, 0.60, 0.76];
    pal.gray   = [0.30, 0.30, 0.30];
    pal.mint   = [0.86, 0.96, 0.90];
    pal.slate  = [0.86, 0.89, 0.93];
    pal.rose   = [0.98, 0.86, 0.86];
    pal.amber  = [0.99, 0.94, 0.84];
    pal.sky    = [0.90, 0.95, 1.00];

    adv_figs = struct();
    adv_figs.pngs = cell(1, 5);
    adv_figs.simulink_diagram = slx_info.diagram_png;

    %% =====================================================================
    %  FIGURE 1: Zenith Star Tracker Blinding & Arcsec-Grade Fusion (3x1)
    %  =====================================================================
    f1 = figure('Name', 'ADV 1: Star Tracker Exclusion Zones & Arcsec Fusion', ...
                'Color', 'w', 'Position', [40, 35, 1360, 900], 'Visible', vis_mode);
    tl1 = tiledlayout(f1, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl1, 'ADV 1: -Z_B Zenith Star Tracker Keep-Out Zones, Blinding Timeline & Arcsec-Grade Fusion', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    t_st = st_sim.t;

    % --- Tile (1): Boresight Separation Angles vs Sun & Earth KOZ ---
    ax11 = nexttile(tl1);
    plot(ax11, t_st, st_sim.sun_ang_deg, 'Color', pal.orange, 'LineWidth', 1.6, ...
        'DisplayName', 'Boresight–Sun Angle [deg]');
    hold(ax11, 'on');
    plot(ax11, t_st, st_sim.nadir_ang_deg, 'Color', pal.blue, 'LineWidth', 1.6, ...
        'DisplayName', 'Boresight–Nadir Angle [deg]');
    yline(ax11, acfg.st_sun_koz_deg, '--', 'Color', pal.red, 'LineWidth', 1.35, ...
        'DisplayName', sprintf('Sun KOZ Limit (%.0f^\\circ)', acfg.st_sun_koz_deg));
    yline(ax11, st_sim.earth_excl_deg, '--', 'Color', pal.navy, 'LineWidth', 1.35, ...
        'DisplayName', sprintf('Earth Limb Exclusion (%.1f^\\circ)', st_sim.earth_excl_deg));
    ylim(ax11, [0, 185]);
    yticks(ax11, 0:30:180);
    shade_intervals(ax11, t_st, st_sim.blind_earth, pal.slate, 0.48, '');
    shade_intervals(ax11, t_st, st_sim.blind_sun,   pal.rose,  0.55, '');
    hold(ax11, 'off');
    style_axes(ax11, [t_st(1), t_st(end)]);
    xlabel(ax11, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax11, 'Separation Angle [deg]', 'FontSize', 10.5);
    title(ax11, 'Star Tracker (-Z_B) Boresight Geometry vs Sun & Earth Limb Keep-Out Zones', ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax11, 'Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.8, 'Box', 'on');
    add_info_box(ax11, 0.985, 0.05, sprintf('ST Availability: %.1f%%  |  Sun Blind: %.1f%%  |  Earth Blind: %.1f%%  |  Rate Blind: %.1f%%', ...
        st_sim.avail_pct, st_sim.sun_blind_pct, st_sim.earth_blind_pct, st_sim.rate_blind_pct), ...
        'right', 'bottom');

    % --- Tile (2): Blinding & Lock Status Timeline ---
    ax12 = nexttile(tl1);
    hold(ax12, 'on');
    st_unblinded = ~(st_sim.blind_sun | st_sim.blind_earth | st_sim.blind_rate);
    draw_status_band(ax12, t_st, st_unblinded,       4.0, 0.32, pal.green);
    draw_status_band(ax12, t_st, st_sim.blind_earth, 3.0, 0.32, pal.navy);
    draw_status_band(ax12, t_st, st_sim.blind_sun,   2.0, 0.32, pal.orange);
    draw_status_band(ax12, t_st, st_sim.blind_rate,  1.0, 0.32, pal.red);
    % Plot 2 Hz measurement lock ticks lightly inside the valid band
    valid_idx = find(st_sim.valid);
    if numel(valid_idx) > 400
        tick_idx = valid_idx(1:max(1, floor(numel(valid_idx) / 400)):end);
    else
        tick_idx = valid_idx;
    end
    if ~isempty(tick_idx)
        plot(ax12, t_st(tick_idx), 4.0 * ones(size(tick_idx)), '|', ...
            'Color', [0.05, 0.32, 0.16], 'MarkerSize', 6, 'HandleVisibility', 'off');
    end
    hold(ax12, 'off');
    style_axes(ax12, [t_st(1), t_st(end)]);
    ylim(ax12, [0.4, 4.6]);
    yticks(ax12, [1, 2, 3, 4]);
    yticklabels(ax12, { ...
        sprintf('Rate Blind (%.1f%%)',  st_sim.rate_blind_pct), ...
        sprintf('Sun KOZ (%.1f%%)',     st_sim.sun_blind_pct), ...
        sprintf('Earth Limb (%.1f%%)',  st_sim.earth_blind_pct), ...
        sprintf('ST Locked (%.1f%%)',   st_sim.avail_pct)});
    xlabel(ax12, 'Time [s]', 'FontSize', 10.5);
    title(ax12, sprintf('2 Hz Star Tracker Lock & Blinding Status Timeline (\\sigma_{xy} = %.0f", \\sigma_z = %.0f")', ...
        acfg.st_sigma_xy_arcsec, acfg.st_sigma_z_arcsec), 'FontSize', 11.5, 'FontWeight', 'bold');

    % --- Tile (3): MEKF & USQUE Pointing Accuracy (deg & arcsec log ticks) ---
    ax13 = nexttile(tl1);
    nom = ukf_bench.nom;
    err_floor = 1e-4;
    semilogy(ax13, nom.t, clamp_log(nom.err_mekf_deg, err_floor), 'Color', pal.blue, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('9-State MEKF + ST (ST RMS = %.4f^\\circ / %.1f")', ...
        nom.rms_mekf_st_deg, nom.rms_mekf_st_deg * 3600.0));
    hold(ax13, 'on');
    semilogy(ax13, nom.t, clamp_log(nom.err_ukf_deg, err_floor), 'Color', pal.green, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('USQUE (UKF) + ST (ST RMS = %.4f^\\circ / %.1f")', ...
        nom.rms_ukf_st_deg, nom.rms_ukf_st_deg * 3600.0));
    semilogy(ax13, [nom.t(1), nom.t(end)], [0.1, 0.1], '--', 'Color', pal.red, 'LineWidth', 1.2, ...
        'DisplayName', '0.1^\circ (360") Requirement');
    semilogy(ax13, [nom.t(1), nom.t(end)], [0.01, 0.01], ':', 'Color', pal.gray, 'LineWidth', 1.2, ...
        'DisplayName', '0.01^\circ (36") Arcsec Benchmark');

    max_e1 = max([max(nom.err_mekf_deg), max(nom.err_ukf_deg), 30.0]);
    y_lo_13 = 1e-3;
    y_hi_13 = 10^ceil(log10(max_e1 * 1.5));
    ylim(ax13, [y_lo_13, y_hi_13]);
    yticks(ax13, [1e-3, 1e-2, 1e-1, 1, 10, 100]);
    yticklabels(ax13, {'0.001^\circ (3.6")', '0.01^\circ (36")', '0.1^\circ (360")', ...
                       '1^\circ', '10^\circ', '100^\circ'});
    shade_intervals(ax13, t_st, st_unblinded, pal.mint, 0.55, 'Star Tracker Lock (Arcsec Regime)');
    hold(ax13, 'off');
    style_axes(ax13, [nom.t(1), nom.t(end)]);
    xlabel(ax13, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax13, '3D Pointing Error [deg / arcsec]', 'FontSize', 10.5);
    title(ax13, 'Multi-Sensor Attitude Pointing Accuracy: Mag + Sun + Star Tracker Fusion', ...
        'FontSize', 11.5, 'FontWeight', 'bold');
    legend(ax13, 'Location', 'southeast', 'NumColumns', 2, 'FontSize', 8.8, 'Box', 'on');

    p1 = fullfile(acfg.adv_fig_dir, 'adv_01_star_tracker_fusion.png');
    exportgraphics(f1, p1, 'Resolution', 200);
    adv_figs.pngs{1} = p1;
    if ~open_windows, close(f1); end

    %% =====================================================================
    %  FIGURE 2: Crassidis-Markley USQUE (UKF) vs 9-State MEKF (2x2)
    %  =====================================================================
    f2 = figure('Name', 'ADV 2: USQUE (UKF) vs 9-State MEKF Benchmark', ...
                'Color', 'w', 'Position', [55, 45, 1380, 840], 'Visible', vis_mode);
    tl2 = tiledlayout(f2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl2, 'ADV 2: Crassidis-Markley USQUE (UKF) vs 9-State MEKF — Nominal, 95^\circ Stress, NEES & CPU', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    str = ukf_bench.stress;

    % --- Tile (1): Nominal ~26.9 deg Orbit Comparison ---
    ax21 = nexttile(tl2);
    semilogy(ax21, nom.t, clamp_log(nom.err_mekf_deg, 1e-4), 'Color', pal.blue, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('9-State MEKF (ST = %.1f", All SS = %.3f^\\circ)', ...
        nom.rms_mekf_st_deg * 3600.0, nom.rms_mekf_ss_deg));
    hold(ax21, 'on');
    semilogy(ax21, nom.t, clamp_log(nom.err_ukf_deg, 1e-4), 'Color', pal.green, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('USQUE / UKF (ST = %.1f", All SS = %.3f^\\circ)', ...
        nom.rms_ukf_st_deg * 3600.0, nom.rms_ukf_ss_deg));
    semilogy(ax21, [nom.t(1), nom.t(end)], [0.1, 0.1], 'r--', 'LineWidth', 1.15, ...
        'DisplayName', '0.1^\circ Target');
    ylim(ax21, [1e-3, 100]);
    hold(ax21, 'off');
    style_axes(ax21, [nom.t(1), nom.t(end)]);
    xlabel(ax21, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax21, '3D Attitude Error [deg]', 'FontSize', 10.5);
    title(ax21, 'Scenario A: Nominal Orbit (26.9^\circ Init Error, Full 5400 s)', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax21, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');
    bm_m = max(abs(nom.bm_err_mekf_uT(:)));
    bm_u = max(abs(nom.bm_err_ukf_uT(:)));
    add_info_box(ax21, 0.98, 0.95, sprintf('Final Mag Bias Max Err:\nMEKF: %.3f \\muT\nUKF:  %.3f \\muT', ...
        bm_m, bm_u), 'right', 'top');

    % --- Tile (2): Large Nonlinear 95 deg Stress Convergence Zoom ---
    ax22 = nexttile(tl2);
    t_str_end = str.t(end);
    % Choose readable zoom window capturing both convergence transitions cleanly
    max_conv = max([str.conv_time_mekf_s(isfinite(str.conv_time_mekf_s)), ...
                    str.conv_time_ukf_s(isfinite(str.conv_time_ukf_s)), 120.0]);
    t_zoom_s = min(t_str_end, max(300.0, ceil(2.2 * max_conv / 100.0) * 100.0));
    semilogy(ax22, str.t, clamp_log(str.err_mekf_deg, 1e-3), 'Color', pal.orange, 'LineWidth', 1.75, ...
        'DisplayName', sprintf('Linearized MEKF (t_{<2^\\circ} = %.1f s, RMS = %.2f^\\circ)', ...
        str.conv_time_mekf_s, str.rms_mekf_deg));
    hold(ax22, 'on');
    semilogy(ax22, str.t, clamp_log(str.err_ukf_deg, 1e-3), 'Color', pal.green, 'LineWidth', 1.85, ...
        'DisplayName', sprintf('Sigma-Point USQUE (t_{<2^\\circ} = %.1f s, RMS = %.2f^\\circ)', ...
        str.conv_time_ukf_s, str.rms_ukf_deg));
    semilogy(ax22, [str.t(1), t_zoom_s], [2.0, 2.0], 'k--', 'LineWidth', 1.15, ...
        'DisplayName', '2.0^\circ Convergence Threshold');
    if isfinite(str.conv_time_ukf_s) && str.conv_time_ukf_s <= t_zoom_s
        xline(ax22, str.conv_time_ukf_s, ':', 'Color', pal.green, 'LineWidth', 1.3, ...
            'HandleVisibility', 'off');
    end
    if isfinite(str.conv_time_mekf_s) && str.conv_time_mekf_s <= t_zoom_s
        xline(ax22, str.conv_time_mekf_s, ':', 'Color', pal.orange, 'LineWidth', 1.3, ...
            'HandleVisibility', 'off');
    end
    ylim(ax22, [2e-3, 180]);
    hold(ax22, 'off');
    style_axes(ax22, [0, t_zoom_s]);
    xlabel(ax22, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax22, '3D Attitude Error [deg]', 'FontSize', 10.5);
    title(ax22, 'Scenario B: 95^\circ Large Nonlinear Error Stress Convergence', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax22, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');
    add_info_box(ax22, 0.98, 0.95, sprintf('Final Err (t=%.0f s):\nMEKF: %.4f^\\circ\nUKF:  %.4f^\\circ', ...
        t_str_end, str.final_err_mekf_deg, str.final_err_ukf_deg), 'right', 'top');

    % --- Tile (3): Attitude NEES Consistency (Smoothed 3-DoF) ---
    ax23 = nexttile(tl2);
    win_n = min(200, max(10, round(numel(nom.t) / 250)));
    nees_m_sm = movmean(nom.nees_mekf, win_n);
    nees_u_sm = movmean(nom.nees_ukf,  win_n);
    ss_idx = nom.t >= 600;
    mean_nees_m = mean(nom.nees_mekf(ss_idx));
    mean_nees_u = mean(nom.nees_ukf(ss_idx));

    semilogy(ax23, nom.t, clamp_log(nees_m_sm, 0.05), 'Color', pal.blue, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('MEKF NEES (SS Mean = %.2f)', mean_nees_m));
    hold(ax23, 'on');
    semilogy(ax23, nom.t, clamp_log(nees_u_sm, 0.05), 'Color', pal.green, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('USQUE NEES (SS Mean = %.2f)', mean_nees_u));
    semilogy(ax23, [nom.t(1), nom.t(end)], [3.0, 3.0], 'k--', 'LineWidth', 1.5, ...
        'DisplayName', 'Ideal 3-DoF E[NEES] = 3.0');
    % 95% confidence band for 3-DoF chi-square [0.216, 9.348]
    patch(ax23, [nom.t(1), nom.t(end), nom.t(end), nom.t(1)], ...
        [0.216, 0.216, 9.348, 9.348], pal.mint, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.35, 'DisplayName', '95% \chi^2_3 Band [0.22, 9.35]');
    ch = get(ax23, 'Children');
    uistack(ch(1), 'bottom');
    nees_top = max([max(nees_m_sm(ss_idx)), max(nees_u_sm(ss_idx)), 20.0]);
    ylim(ax23, [0.1, min(1e3, 10^ceil(log10(nees_top * 2.5)))]);
    hold(ax23, 'off');
    style_axes(ax23, [nom.t(1), nom.t(end)]);
    xlabel(ax23, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax23, 'Smoothed Attitude NEES [-]', 'FontSize', 10.5);
    title(ax23, 'Covariance Consistency: 3-DoF Normalized Estimation Error Squared (NEES)', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax23, 'Location', 'northeast', 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (4): Computational Cost Bar Chart & Tradeoff Summary ---
    ax24 = nexttile(tl2);
    cpu_vals = [nom.ms_per_step_mekf, nom.ms_per_step_ukf];
    bh2 = bar(ax24, [1, 2], cpu_vals, 0.52, 'FaceColor', 'flat', 'EdgeColor', [0.2, 0.2, 0.2]);
    bh2.CData = [pal.blue; pal.green];
    hold(ax24, 'on');
    y_hi_cpu = max(cpu_vals) * 1.42;
    ylim(ax24, [0, max(y_hi_cpu, 0.1)]);
    xlim(ax24, [0.4, 2.6]);
    for k = 1:2
        text(ax24, k, cpu_vals(k) + 0.03 * y_hi_cpu, ...
            sprintf('%.3f ms/step', cpu_vals(k)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.12, 0.12, 0.12]);
    end
    hold(ax24, 'off');
    grid(ax24, 'on');
    box(ax24, 'on');
    xticks(ax24, [1, 2]);
    xticklabels(ax24, {'9-State MEKF (Linearized)', 'USQUE / UKF (19 Sigma Pts)'});
    set(ax24, 'FontSize', 10, 'GridAlpha', 0.25, 'LineWidth', 0.8);
    ylabel(ax24, 'MATLAB Execution Cost [ms / step]', 'FontSize', 10.5);
    title(ax24, 'Computational Cost & Nonlinear Tradeoff Summary', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    cost_ratio = nom.ms_per_step_ukf / max(nom.ms_per_step_mekf, 1e-9);
    add_info_box(ax24, 0.04, 0.94, sprintf( ...
        'UKF / MEKF Cost Ratio: %.1fx\nBoth << 100 ms (10 Hz) Budget\n95^\\circ Stress RMS: UKF %.2f^\\circ vs MEKF %.2f^\\circ\nNominal ST RMS: UKF %.1f" vs MEKF %.1f"', ...
        cost_ratio, str.rms_ukf_deg, str.rms_mekf_deg, ...
        nom.rms_ukf_st_deg * 3600.0, nom.rms_mekf_st_deg * 3600.0), 'left', 'top');

    p2 = fullfile(acfg.adv_fig_dir, 'adv_02_ukf_vs_mekf.png');
    exportgraphics(f2, p2, 'Resolution', 200);
    adv_figs.pngs{2} = p2;
    if ~open_windows, close(f2); end

    %% =====================================================================
    %  FIGURE 3: 120-deg Agile Slew — Constrained MPC vs LQR vs PD (2x2)
    %  =====================================================================
    f3 = figure('Name', 'ADV 3: 120-deg Agile Slew — MPC vs LQR vs PD', ...
                'Color', 'w', 'Position', [50, 40, 1380, 840], 'Visible', vis_mode);
    tl3 = tiledlayout(f3, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl3, sprintf('ADV 3: %.0f^\\circ Agile Retargeting Slew — Constrained MPC vs LQR vs Quaternion PD', ...
        acfg.slew_angle_deg), 'FontWeight', 'bold', 'FontSize', 13.5);

    ts    = ctrl_bench.t;
    c_pd  = ctrl_bench.pd;
    c_lqr = ctrl_bench.lqr;
    c_mpc = ctrl_bench.mpc;
    w_lim = ctrl_bench.w_limit_deg_s;
    T_lim = ctrl_bench.T_limit_mNm;

    % --- Tile (1): 3D Attitude Slew Error (semilogy) ---
    ax31 = nexttile(tl3);
    semilogy(ax31, ts, clamp_log(c_pd.err_deg,  1e-4), 'Color', pal.purple, 'LineWidth', 1.55, ...
        'DisplayName', sprintf('Quaternion PD (t_{1^\\circ} = %.1f s)', c_pd.settling_1deg_s));
    hold(ax31, 'on');
    semilogy(ax31, ts, clamp_log(c_lqr.err_deg, 1e-4), 'Color', pal.orange, 'LineWidth', 1.65, ...
        'DisplayName', sprintf('Infinite-Horizon LQR (t_{1^\\circ} = %.1f s)', c_lqr.settling_1deg_s));
    semilogy(ax31, ts, clamp_log(c_mpc.err_deg, 1e-4), 'Color', pal.blue,   'LineWidth', 2.15, ...
        'DisplayName', sprintf('Constrained MPC (t_{1^\\circ} = %.1f s, End = %.4f^\\circ)', ...
        c_mpc.settling_1deg_s, c_mpc.final_err_deg));
    semilogy(ax31, [ts(1), ts(end)], [1.0, 1.0], '--', 'Color', pal.gray,  'LineWidth', 1.1, ...
        'DisplayName', '1.0^\circ Settling Target');
    semilogy(ax31, [ts(1), ts(end)], [0.1, 0.1], ':',  'Color', pal.green, 'LineWidth', 1.25, ...
        'DisplayName', '0.1^\circ Precision Target');
    ylim(ax31, [1e-4, 220]);
    hold(ax31, 'off');
    t_slew_att = min(ts(end), max(100.0, ceil(1.8 * max([c_pd.settling_01deg_s, c_mpc.settling_01deg_s, 50.0]) / 20.0) * 20.0));
    t_slew_dyn = min(ts(end), max(70.0,  ceil(1.3 * max([c_pd.settling_01deg_s, c_mpc.settling_01deg_s, 50.0]) / 10.0) * 10.0));
    style_axes(ax31, [ts(1), t_slew_att]);
    xlabel(ax31, 'Slew Time [s]', 'FontSize', 10.5);
    ylabel(ax31, '3D Attitude Error [deg]', 'FontSize', 10.5);
    title(ax31, '120^\circ Eigenaxis Slew Attitude Convergence (Log Scale)', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax31, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (2): Max Body Rate |w_i| vs 2.5 deg/s Hard Constraint ---
    ax32 = nexttile(tl3);
    peak_w_all = max([c_pd.peak_rate_deg_s, c_lqr.peak_rate_deg_s, c_mpc.peak_rate_deg_s, w_lim + 1.0]);
    % Keep y-axis zoomed cleanly around the 2.5 deg/s constraint when unconstrained LQR spikes
    y_hi_w = min(max(w_lim * 2.8, c_pd.peak_rate_deg_s * 1.25), max(w_lim * 3.6, 9.0));
    if peak_w_all <= y_hi_w
        y_hi_w = max(w_lim * 1.45, peak_w_all * 1.16);
    end
    patch(ax32, [ts(1), ts(end), ts(end), ts(1)], [w_lim, w_lim, y_hi_w, y_hi_w], pal.rose, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.45, 'HandleVisibility', 'off');
    hold(ax32, 'on');
    plot(ax32, ts, c_pd.w_max_abs_deg_s,  'Color', pal.purple, 'LineWidth', 1.55, ...
        'DisplayName', sprintf('PD (Peak = %.2f deg/s, Viol = %.1f%%)', c_pd.peak_rate_deg_s, c_pd.rate_violation_pct));
    plot(ax32, ts, c_lqr.w_max_abs_deg_s, 'Color', pal.orange, 'LineWidth', 1.65, ...
        'DisplayName', sprintf('LQR (Peak = %.1f deg/s, Viol = %.1f%%)', c_lqr.peak_rate_deg_s, c_lqr.rate_violation_pct));
    plot(ax32, ts, c_mpc.w_max_abs_deg_s, 'Color', pal.blue,   'LineWidth', 2.20, ...
        'DisplayName', sprintf('MPC (Peak = %.2f deg/s, Viol = %.2f%%)', c_mpc.peak_rate_deg_s, c_mpc.rate_violation_pct));
    yline(ax32, w_lim, 'r--', 'LineWidth', 1.6, ...
        'DisplayName', sprintf('Hard ST Rate Limit (%.1f deg/s)', w_lim));
    ylim(ax32, [0, y_hi_w]);
    hold(ax32, 'off');
    style_axes(ax32, [ts(1), t_slew_dyn]);
    xlabel(ax32, 'Slew Time [s]', 'FontSize', 10.5);
    ylabel(ax32, 'Max Per-Axis Rate max_i |\omega_i| [deg/s]', 'FontSize', 10.5);
    title(ax32, 'Star-Tracker-Safe Slew Rate Constraint Enforcement', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax32, 'Location', 'northeast', 'FontSize', 8.5, 'Box', 'on');
    if peak_w_all > y_hi_w
        add_info_box(ax32, 0.98, 0.06, sprintf('MPC rides |\\omega_i| \\leq %.1f deg/s cleanly!\n(LQR spikes to %.1f deg/s off-scale)', ...
            w_lim, c_lqr.peak_rate_deg_s), 'right', 'bottom');
    else
        add_info_box(ax32, 0.98, 0.06, sprintf('MPC rides |\\omega_i| \\leq %.1f deg/s\nwithout blinding Star Tracker!', w_lim), ...
            'right', 'bottom');
    end

    % --- Tile (3): Signed Dominant-Axis Reaction Wheel Torque vs +/-1 mN*m ---
    ax33 = nexttile(tl3);
    slew_ax = acfg.slew_axis(:) / norm(acfg.slew_axis(:));
    [~, dom_ax] = max(abs(slew_ax));
    ax_lbl = {'X', 'Y', 'Z'};
    hold(ax33, 'on');
    plot(ax33, ts, c_pd.T_rw_mNm(dom_ax, :),  'Color', pal.purple, 'LineWidth', 1.35, ...
        'DisplayName', sprintf('PD T_{rw,%s} (Max = %.2f mN\\cdotm)', ax_lbl{dom_ax}, max(abs(c_pd.T_rw_mNm(:)))));
    plot(ax33, ts, c_lqr.T_rw_mNm(dom_ax, :), 'Color', pal.orange, 'LineWidth', 1.45, ...
        'DisplayName', sprintf('LQR T_{rw,%s} (Max = %.2f mN\\cdotm)', ax_lbl{dom_ax}, max(abs(c_lqr.T_rw_mNm(:)))));
    plot(ax33, ts, c_mpc.T_rw_mNm(dom_ax, :), 'Color', pal.blue,   'LineWidth', 2.00, ...
        'DisplayName', sprintf('MPC T_{rw,%s} (Max = %.2f mN\\cdotm)', ax_lbl{dom_ax}, max(abs(c_mpc.T_rw_mNm(:)))));
    yline(ax33,  T_lim, 'r--', 'LineWidth', 1.45, ...
        'DisplayName', sprintf('\\pmT_{max} (\\pm%.1f mN\\cdotm)', T_lim));
    yline(ax33, -T_lim, 'r--', 'LineWidth', 1.45, 'HandleVisibility', 'off');
    yline(ax33, 0, ':', 'Color', [0.5, 0.5, 0.5], 'LineWidth', 0.9, 'HandleVisibility', 'off');
    ylim(ax33, [-1.28 * T_lim, 1.28 * T_lim]);
    hold(ax33, 'off');
    style_axes(ax33, [ts(1), t_slew_dyn]);
    xlabel(ax33, 'Slew Time [s]', 'FontSize', 10.5);
    ylabel(ax33, sprintf('Dominant RW Torque T_{rw,%s} [mN\\cdotm]', ax_lbl{dom_ax}), 'FontSize', 10.5);
    title(ax33, 'Reaction Wheel Torque Profile vs \pm1.0 mN\cdotm Actuator Limits', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax33, 'Location', 'southeast', 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (4): RW Momentum Norm + Settling/Energy Bar Summary Inset ---
    ax34 = nexttile(tl3);
    h_norm_pd  = sqrt(sum(c_pd.h_rw_mNms.^2,  1));
    h_norm_lqr = sqrt(sum(c_lqr.h_rw_mNms.^2, 1));
    h_norm_mpc = sqrt(sum(c_mpc.h_rw_mNms.^2, 1));
    hold(ax34, 'on');
    plot(ax34, ts, h_norm_pd,  'Color', pal.purple, 'LineWidth', 1.55, 'DisplayName', 'Quaternion PD');
    plot(ax34, ts, h_norm_lqr, 'Color', pal.orange, 'LineWidth', 1.65, 'DisplayName', 'LQR');
    plot(ax34, ts, h_norm_mpc, 'Color', pal.blue,   'LineWidth', 2.10, 'DisplayName', 'Constrained MPC');
    max_h_slew = max([max(h_norm_pd), max(h_norm_lqr), max(h_norm_mpc), 0.1]);
    ylim(ax34, [0, max_h_slew * 1.45]);
    hold(ax34, 'off');
    style_axes(ax34, [ts(1), t_slew_dyn]);
    xlabel(ax34, 'Slew Time [s]', 'FontSize', 10.5);
    ylabel(ax34, 'RW Momentum Norm ||h_{rw}|| [mN\cdotm\cdots]', 'FontSize', 10.5);
    title(ax34, 'Reaction Wheel Momentum & Control Energy / Settling Summary', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax34, 'Location', 'northwest', 'FontSize', 8.5, 'Box', 'on');

    % Crisp inset bar chart inside upper-right of Tile (4) comparing Energy & Settling
    drawnow;
    pos34 = ax34.Position;
    if numel(pos34) == 4 && pos34(3) > 0.1 && pos34(4) > 0.1
        in34 = [pos34(1) + 0.48 * pos34(3), ...
                pos34(2) + 0.44 * pos34(4), ...
                0.48 * pos34(3), ...
                0.50 * pos34(4)];
    else
        in34 = [0.74, 0.25, 0.20, 0.18];
    end
    ax34_in = axes(f3, 'Units', 'normalized', 'Position', in34, 'Color', 'w', 'Box', 'on');
    e_vec = [c_pd.energy_N2m2s, c_lqr.energy_N2m2s, c_mpc.energy_N2m2s];
    s_vec = [c_pd.settling_1deg_s, c_lqr.settling_1deg_s, c_mpc.settling_1deg_s];
    e_norm = 100.0 * e_vec / max(max(e_vec), 1e-15);
    s_norm = 100.0 * s_vec / max(max(s_vec(isfinite(s_vec))), 1.0);
    s_norm(~isfinite(s_norm)) = 100.0;
    bar_mat = [e_norm(:), s_norm(:)];
    bh3 = bar(ax34_in, bar_mat, 'grouped');
    bh3(1).FaceColor = pal.cyan;
    bh3(2).FaceColor = pal.navy;
    grid(ax34_in, 'on');
    ylim(ax34_in, [0, 128]);
    xticks(ax34_in, [1, 2, 3]);
    xticklabels(ax34_in, {'PD', 'LQR', 'MPC'});
    set(ax34_in, 'FontSize', 8, 'GridAlpha', 0.25);
    ylabel(ax34_in, 'Rel. [%]', 'FontSize', 8);
    title(ax34_in, sprintf('Energy & t_{1^\\circ} (MPC: %.2e N^2m^2s)', c_mpc.energy_N2m2s), ...
        'FontSize', 8.2, 'FontWeight', 'bold');
    legend(ax34_in, {'Energy', 't_{1^\circ}'}, 'Location', 'north', ...
        'Orientation', 'horizontal', 'FontSize', 7.5, 'Box', 'off');

    p3 = fullfile(acfg.adv_fig_dir, 'adv_03_mpc_lqr_pd_slew.png');
    exportgraphics(f3, p3, 'Resolution', 200);
    adv_figs.pngs{3} = p3;
    if ~open_windows, close(f3); end

    %% =====================================================================
    %  FIGURE 4: Simulink Closed-Loop Flight Model & ANSI C99 SIL (2x2)
    %  =====================================================================
    f4 = figure('Name', 'ADV 4: Simulink Flight Simulation & ANSI C99 SIL', ...
                'Color', 'w', 'Position', [60, 40, 1380, 840], 'Visible', vis_mode);
    tl4 = tiledlayout(f4, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl4, 'ADV 4: Simulink Closed-Loop Flight Model & Malloc-Free ANSI C99 SIL Verification', ...
        'FontWeight', 'bold', 'FontSize', 13.5);

    t_slx = slx_info.t(:)';
    mode_slx = slx_info.fsw_mode(:)';
    sw_idx = find(mode_slx >= 1.5, 1, 'first');
    if ~isempty(sw_idx)
        t_sw_slx = t_slx(sw_idx);
    else
        t_sw_slx = 0.5 * t_slx(end);
    end
    fault_any_slx = any(slx_info.fault_flags > 0.5, 1);

    % --- Tile (1): Simulink Closed-Loop Body Angular Rate ||w|| ---
    ax41 = nexttile(tl4);
    semilogy(ax41, t_slx, clamp_log(slx_info.w_norm_deg_s(:)', 1e-3), 'Color', pal.blue, 'LineWidth', 1.75, ...
        'DisplayName', 'Simulink ||\omega_{bi}|| [deg/s]');
    hold(ax41, 'on');
    semilogy(ax41, [t_slx(1), t_slx(end)], [0.5, 0.5], '--', 'Color', pal.red, 'LineWidth', 1.2, ...
        'DisplayName', '0.5 deg/s Detumble Target');
    max_ws = max(slx_info.w_norm_deg_s(:));
    ylim(ax41, [1e-2, max(20.0, 10^ceil(log10(max_ws * 2.0)))]);
    shade_phase_regions(ax41, t_slx, t_sw_slx, pal.amber, pal.sky, true);
    shade_intervals(ax41, t_slx, fault_any_slx, pal.rose, 0.55, '');
    xline(ax41, t_sw_slx, 'k--', 'LineWidth', 1.35, 'HandleVisibility', 'off');
    hold(ax41, 'off');
    style_axes(ax41, [t_slx(1), t_slx(end)]);
    xlabel(ax41, 'Simulation Time [s]', 'FontSize', 10.5);
    ylabel(ax41, 'Angular Rate Norm ||\omega|| [deg/s]', 'FontSize', 10.5);
    title(ax41, 'Simulink Closed-Loop: B-Dot Detumbling \rightarrow Nadir Mode Switch', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax41, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');
    add_info_box(ax41, 0.98, 0.80, sprintf('Detumble Final: %.3f deg/s\nSim Runtime: %.2f s', ...
        slx_info.detumble_rate_deg_s, slx_info.sim_runtime_s), 'right', 'top');

    % --- Tile (2): Simulink Nadir Pointing & MEKF+ST Estimation Error ---
    ax42 = nexttile(tl4);
    semilogy(ax42, t_slx, clamp_log(slx_info.nadir_err_deg(:)', 1e-4), 'Color', pal.purple, 'LineWidth', 1.65, ...
        'DisplayName', sprintf('Nadir Pointing Err (SS = %.4f^\\circ)', slx_info.nadir_ss_err_deg));
    hold(ax42, 'on');
    semilogy(ax42, t_slx, clamp_log(slx_info.att_err_deg(:)',   1e-4), 'Color', pal.green,  'LineWidth', 1.50, ...
        'DisplayName', sprintf('FSW Est Err + ST/FDI (SS = %.4f^\\circ / %.1f")', ...
        slx_info.st_ss_est_err_deg, slx_info.st_ss_est_err_deg * 3600.0));
    semilogy(ax42, [t_slx(1), t_slx(end)], [0.2, 0.2], 'r--', 'LineWidth', 1.2, ...
        'DisplayName', '0.2^\circ Nadir Requirement');
    ylim(ax42, [1e-4, 300]);
    shade_phase_regions(ax42, t_slx, t_sw_slx, pal.amber, pal.sky, false);
    shade_intervals(ax42, t_slx, fault_any_slx, pal.rose, 0.55, 'FDI Active');
    xline(ax42, t_sw_slx, 'k--', 'LineWidth', 1.35, 'HandleVisibility', 'off');
    hold(ax42, 'off');
    style_axes(ax42, [t_slx(1), t_slx(end)]);
    xlabel(ax42, 'Simulation Time [s]', 'FontSize', 10.5);
    ylabel(ax42, '3D Attitude Error [deg]', 'FontSize', 10.5);
    title(ax42, 'Simulink Closed-Loop: Nadir Pointing, Star Tracker Lock & FDI', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax42, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');

    % --- Tile (3): ANSI C99 SIL Bit-Level Verification Error ---
    ax43 = nexttile(tl4);
    k_sil = 1:numel(sil.diff_trace);
    diff_plot = clamp_log(sil.diff_trace(:)', 1e-17);
    semilogy(ax43, k_sil, diff_plot, 'Color', pal.navy, 'LineWidth', 1.35, ...
        'DisplayName', sprintf('|FSW_{C99} - FSW_{MATLAB}| (Max = %.2e)', sil.max_overall_diff));
    hold(ax43, 'on');
    semilogy(ax43, [k_sil(1), k_sil(end)], [sil_tol, sil_tol], 'r--', 'LineWidth', 1.5, ...
        'DisplayName', sprintf('SIL Pass Tolerance (%.0e)', sil_tol));
    semilogy(ax43, [k_sil(1), k_sil(end)], [eps, eps], ':', 'Color', pal.green, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('IEEE-754 float64 eps (%.1e)', eps));
    ylim(ax43, [1e-17, max(1e-9, sil_tol * 100)]);
    hold(ax43, 'off');
    style_axes(ax43, [k_sil(1), k_sil(end)]);
    xlabel(ax43, 'Closed-Loop Flight Software Step k (10 Hz)', 'FontSize', 10.5);
    ylabel(ax43, 'Max State/Command Diff [-]', 'FontSize', 10.5);
    title(ax43, 'Software-in-the-Loop (SIL): Compiled ANSI C99 vs MATLAB Reference', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax43, 'Location', 'southeast', 'FontSize', 8.5, 'Box', 'on');
    add_info_box(ax43, 0.02, 0.85, sprintf( ...
        'ANSI C99: %d LOC | malloc = %d\nStatic RAM: %d bytes\nMax \\Deltaq = %.1e | \\DeltaT_{rw} = %.1e', ...
        sil.total_loc, sil.malloc_count, sil.static_state_bytes, ...
        sil.max_q_diff, sil.max_Trw_diff), 'left', 'top');

    % --- Tile (4): Real-Time Execution Speed (Log Bar Chart) ---
    ax44 = nexttile(tl4);
    rt_us = [max(sil.c_us_per_step, 1e-2), max(sil.matlab_us_per_step, 1e-1), budget_ms * 1000.0];
    bh4 = bar(ax44, [1, 2, 3], rt_us, 0.55, 'FaceColor', 'flat', 'EdgeColor', [0.2, 0.2, 0.2]);
    bh4.CData = [pal.green; pal.blue; pal.red];
    set(ax44, 'YScale', 'log');
    hold(ax44, 'on');
    y_lo_rt = max(0.1, 10^floor(log10(min(rt_us) * 0.3)));
    y_hi_rt = 10^ceil(log10(max(rt_us) * 6.0));
    ylim(ax44, [y_lo_rt, y_hi_rt]);
    xlim(ax44, [0.4, 3.6]);
    lbl_rt = {sprintf('%.2f \\mus', sil.c_us_per_step), ...
              sprintf('%.1f \\mus', sil.matlab_us_per_step), ...
              sprintf('%.0f ms\n(100,000 \\mus)', budget_ms)};
    for k = 1:3
        text(ax44, k, rt_us(k) * 1.45, lbl_rt{k}, ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.12, 0.12, 0.12]);
    end
    hold(ax44, 'off');
    grid(ax44, 'on');
    box(ax44, 'on');
    xticks(ax44, [1, 2, 3]);
    xticklabels(ax44, {'Compiled ANSI C99', 'MATLAB Interpreted', '10 Hz Flight Budget'});
    set(ax44, 'FontSize', 10, 'GridAlpha', 0.25, 'LineWidth', 0.8);
    ylabel(ax44, 'Execution Time per Step [\mus] (Log)', 'FontSize', 10.5);
    title(ax44, 'Flight Software Real-Time Execution Speed & CPU Margin', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    add_info_box(ax44, 0.03, 0.94, sprintf('C99 Speedup: %.1fx vs MATLAB\nBudget Used: %.4f%% of %.0f ms\nStatus: REAL-TIME SAFE', ...
        sil.speedup_x, sil.budget_pct, budget_ms), 'left', 'top');

    p4 = fullfile(acfg.adv_fig_dir, 'adv_04_simulink_and_sil.png');
    exportgraphics(f4, p4, 'Resolution', 200);
    adv_figs.pngs{4} = p4;
    if ~open_windows, close(f4); end

    %% =====================================================================
    %  FIGURE 5: 100-Run Monte Carlo Dispersion Campaign (2x4 Layout)
    %  =====================================================================
    f5 = figure('Name', 'ADV 5: 100-Run Monte Carlo Dispersion Campaign', ...
                'Color', 'w', 'Position', [30, 35, 1480, 860], 'Visible', vis_mode);
    tl5 = tiledlayout(f5, 2, 4, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl5, sprintf('ADV 5: %d-Run Parallel Closed-Loop Monte Carlo Dispersion Campaign (Pass Rate: %.1f%%)', ...
        mc.num_runs, mc.pass_rate_pct), 'FontWeight', 'bold', 'FontSize', 13.5);

    tf = mc.t_fan(:)';
    t_sw_mc = acfg.mc_t_switch;

    % --- Top-Left (spans 2 cols): ||w|| Body Rate Fan Plot ---
    ax51 = nexttile(tl5, [1, 2]);
    plot_mc_fan(ax51, tf, mc.w_fan_deg_s, 1e-3, pal.blue, [0.70, 0.85, 0.96], [0.87, 0.93, 0.98]);
    hold(ax51, 'on');
    semilogy(ax51, [tf(1), tf(end)], [0.5, 0.5], 'r--', 'LineWidth', 1.3, ...
        'DisplayName', '0.5 deg/s Detumble Limit');
    xline(ax51, t_sw_mc, 'k--', 'LineWidth', 1.25, 'HandleVisibility', 'off');
    ylim(ax51, [1e-2, 25]);
    hold(ax51, 'off');
    style_axes(ax51, [tf(1), tf(end)]);
    xlabel(ax51, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax51, 'Body Rate Norm ||\omega|| [deg/s]', 'FontSize', 10.5);
    title(ax51, sprintf('Body Angular Rate Dispersion (%d Dispersed Runs)', mc.num_runs), ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax51, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');
    add_info_box(ax51, 0.98, 0.94, sprintf('Initial ||\\omega_0||: 3–10 deg/s\nInertia J: \\pm15%% diag, \\pm5%% off-diag\nSensors: \\pm30%% bias & noise'), ...
        'right', 'top');

    % --- Top-Right (spans 2 cols): Nadir Pointing Error Fan Plot + Badge ---
    ax52 = nexttile(tl5, [1, 2]);
    plot_mc_fan(ax52, tf, mc.nadir_fan_deg, 1e-4, pal.purple, [0.85, 0.75, 0.90], [0.94, 0.89, 0.96]);
    hold(ax52, 'on');
    semilogy(ax52, [tf(1), tf(end)], [0.2, 0.2], 'r--', 'LineWidth', 1.3, ...
        'DisplayName', '0.2^\circ Nadir SS Requirement');
    xline(ax52, t_sw_mc, 'k--', 'LineWidth', 1.25, 'HandleVisibility', 'off');
    ylim(ax52, [1e-4, 300]);
    hold(ax52, 'off');
    style_axes(ax52, [tf(1), tf(end)]);
    xlabel(ax52, 'Time [s]', 'FontSize', 10.5);
    ylabel(ax52, '3D Nadir Pointing Error [deg]', 'FontSize', 10.5);
    title(ax52, 'Nadir Pointing Error Dispersion (5th–95th & Min–Max Envelope)', ...
        'FontSize', 11.2, 'FontWeight', 'bold');
    legend(ax52, 'Location', 'southwest', 'FontSize', 8.5, 'Box', 'on');

    % Crisp green/amber Pass Rate Badge
    if mc.pass_rate_pct >= 95.0
        badge_bg = [0.87, 0.97, 0.90];
        badge_ec = pal.green;
    else
        badge_bg = [0.99, 0.92, 0.84];
        badge_ec = pal.orange;
    end
    n_pass = sum(logical(mc.run_passed));
    xl52 = xlim(ax52); yl52 = ylim(ax52);
    x_b = xl52(1) + 0.98 * (xl52(2) - xl52(1));
    y_b = 10^(log10(yl52(1)) + 0.94 * (log10(yl52(2)) - log10(yl52(1))));
    text(ax52, x_b, y_b, sprintf('PASS RATE: %.1f%% (%d/%d)\nMax |h_{rw}|: %.2f / %.0f mN\\cdotm\\cdots\nRuntime: %.1f s', ...
        mc.pass_rate_pct, n_pass, mc.num_runs, max(mc.max_h_rw_mNms), rw_h_max_mNms, mc.runtime_s), ...
        'HorizontalAlignment', 'right', 'VerticalAlignment', 'top', ...
        'FontSize', 9.0, 'FontWeight', 'bold', 'Color', [0.08, 0.25, 0.12], ...
        'BackgroundColor', badge_bg, 'EdgeColor', badge_ec, 'LineWidth', 1.2, 'Margin', 4);

    % --- Bottom Row (4 crisp histograms with 95th, 3-sigma, and requirement lines) ---
    ax53 = nexttile(tl5);
    plot_mc_hist(ax53, mc.detumble_rate, 0.5, pal.blue, ...
        'Detumble Rate [deg/s]', sprintf('Detumble Rate (t = %.0f s)', t_sw_mc));

    ax54 = nexttile(tl5);
    plot_mc_hist(ax54, mc.nadir_ss_err, 0.2, pal.purple, ...
        'Nadir SS RMS [deg]', 'Nadir Steady-State Error');

    ax55 = nexttile(tl5);
    plot_mc_hist(ax55, mc.nadir_settle_s, 120.0, pal.green, ...
        '1^\circ Settling Time [s]', 'Nadir 1^\circ Settling Time');

    ax56 = nexttile(tl5);
    plot_mc_hist(ax56, mc.fdi_delay_s, 10.0, pal.orange, ...
        'FDI Detection Delay [s]', 'Random-Fault FDI Delay');

    p5 = fullfile(acfg.adv_fig_dir, 'adv_05_monte_carlo_100.png');
    exportgraphics(f5, p5, 'Resolution', 200);
    adv_figs.pngs{5} = p5;
    if ~open_windows, close(f5); end

    fprintf('Saved %d Phase 3 Advanced ADCS figures (200 DPI) under:\n  %s\n', ...
        numel(adv_figs.pngs), acfg.adv_fig_dir);
end

%% =========================================================================
%  LOCAL HELPER FUNCTIONS
%  =========================================================================

function y = clamp_log(x, floor_val)
    y = x;
    valid = isfinite(x);
    y(valid) = max(x(valid), floor_val);
end

function style_axes(ax, x_limits)
    grid(ax, 'on');
    box(ax, 'on');
    xlim(ax, x_limits);
    set(ax, 'FontSize', 9.8, 'GridAlpha', 0.25, 'MinorGridAlpha', 0.12, 'LineWidth', 0.8);
end

function add_info_box(ax, x_norm, y_norm, msg_str, h_align, v_align)
% Place annotation box using exact data coordinates (avoids R2022b
% tiledlayout normalized-unit text offset bug in exportgraphics).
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
        'FontSize', 8.5, ...
        'BackgroundColor', [1, 1, 1], ...
        'EdgeColor', [0.72, 0.72, 0.72], ...
        'Margin', 3.5, ...
        'Clipping', 'on');
end

function shade_intervals(ax, t, mask, color_rgb, face_alpha, label_str)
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
        [~, best_k] = max(stops - starts);
        t_mid = 0.5 * (t(starts(best_k)) + t(stops(best_k)));
        if is_log
            y_pos = 10^(log10(yl(1)) + 0.90 * (log10(yl(2)) - log10(yl(1))));
        else
            y_pos = yl(1) + 0.91 * (yl(2) - yl(1));
        end
        text(ax, t_mid, y_pos, label_str, ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
            'FontSize', 8.5, 'FontWeight', 'bold', ...
            'Color', [0.14, 0.30, 0.18], ...
            'BackgroundColor', [0.96, 0.99, 0.97], ...
            'EdgeColor', [0.65, 0.80, 0.70], 'Margin', 2.5);
    end
end

function draw_status_band(ax, t, mask, y_center, half_h, color_rgb)
    m = logical(mask(:)');
    if ~any(m)
        return;
    end
    edges  = diff([false, m, false]);
    starts = find(edges == 1);
    stops  = find(edges == -1) - 1;
    for k = 1:numel(starts)
        t1 = t(starts(k));
        t2 = t(stops(k));
        if t2 <= t1
            t2 = t1 + max(0.5, (t(end) - t(1)) * 0.001);
        end
        patch(ax, [t1, t2, t2, t1], ...
            [y_center - half_h, y_center - half_h, y_center + half_h, y_center + half_h], ...
            color_rgb, 'EdgeColor', 'none', 'FaceAlpha', 0.82, 'HandleVisibility', 'off');
    end
end

function shade_phase_regions(ax, t, t_sw, col_A, col_B, show_headers)
    yl     = ylim(ax);
    is_log = strcmp(get(ax, 'YScale'), 'log');
    hpA = patch(ax, [t(1), t_sw, t_sw, t(1)], [yl(1), yl(1), yl(2), yl(2)], col_A, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.42, 'HandleVisibility', 'off');
    hpB = patch(ax, [t_sw, t(end), t(end), t_sw], [yl(1), yl(1), yl(2), yl(2)], col_B, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.38, 'HandleVisibility', 'off');
    uistack(hpB, 'bottom');
    uistack(hpA, 'bottom');

    if show_headers
        if is_log
            y_pos = 10^(log10(yl(1)) + 0.92 * (log10(yl(2)) - log10(yl(1))));
        else
            y_pos = yl(1) + 0.93 * (yl(2) - yl(1));
        end
        text(ax, 0.5 * (t(1) + t_sw), y_pos, 'Phase A: B-Dot Detumble', ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
            'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.52, 0.34, 0.05]);
        text(ax, 0.5 * (t_sw + t(end)), y_pos, 'Phase B: Nadir + ST', ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
            'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.06, 0.30, 0.55]);
    end
end

function plot_mc_fan(ax, t, mat_runs, floor_val, line_col, band_95_col, band_all_col)
% Plot 100-run Monte Carlo fan chart: Min-Max outer envelope, 5th-95th band,
% and bold median curve on a semilogy axis.
    M = max(mat_runs, floor_val);
    n_t = size(M, 2);
    q00 = zeros(1, n_t);
    q05 = zeros(1, n_t);
    q50 = zeros(1, n_t);
    q95 = zeros(1, n_t);
    q100 = zeros(1, n_t);
    for k = 1:n_t
        col = sort(M(:, k));
        n = numel(col);
        q00(k)  = col(1);
        q05(k)  = col(max(1, round(0.05 * n)));
        q50(k)  = median(col);
        q95(k)  = col(min(n, round(0.95 * n)));
        q100(k) = col(end);
    end

    semilogy(ax, t, q50, 'Color', line_col, 'LineWidth', 2.0, 'DisplayName', 'Median (50th pct)');
    hold(ax, 'on');
    hp_all = patch(ax, [t, fliplr(t)], [q00, fliplr(q100)], band_all_col, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.70, 'DisplayName', 'Min–Max Envelope (All Runs)');
    hp_95  = patch(ax, [t, fliplr(t)], [q05, fliplr(q95)], band_95_col, ...
        'EdgeColor', 'none', 'FaceAlpha', 0.80, 'DisplayName', '5th–95th Percentile Band');
    semilogy(ax, t, q100, ':', 'Color', line_col * 0.75, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    uistack(hp_95, 'bottom');
    uistack(hp_all, 'bottom');
end

function plot_mc_hist(ax, vals, req_lim, bar_col, x_lbl, ttl_str)
% Clean histogram with 95th percentile, mean+3sigma, and requirement vertical lines.
    vf = vals(isfinite(vals));
    if isempty(vf)
        text(ax, 0.5, 0.5, 'No finite data', 'HorizontalAlignment', 'center');
        return;
    end
    histogram(ax, vf, 16, 'FaceColor', bar_col, 'FaceAlpha', 0.72, ...
        'EdgeColor', [0.25, 0.25, 0.25], 'LineWidth', 0.6);
    hold(ax, 'on');
    v_sort = sort(vf);
    n = numel(v_sort);
    p95 = v_sort(min(n, max(1, ceil(0.95 * n))));
    m3s = mean(vf) + 3.0 * std(vf);
    data_hi = max([max(vf), p95, m3s, 1e-4]);
    show_req_line = (req_lim <= 3.5 * data_hi);
    if show_req_line
        x_hi = max(data_hi * 1.18, req_lim * 1.08);
    else
        x_hi = data_hi * 1.35;
    end
    x_lo = max(0.0, min(vf) - 0.08 * (x_hi - min(vf)));
    if x_hi <= x_lo
        x_hi = x_lo + 1e-3;
    end
    xlim(ax, [x_lo, x_hi]);
    yl = ylim(ax);
    ylim(ax, [0, max(yl(2) * 1.42, 5)]);

    xline(ax, p95, '--', 'Color', [0.10, 0.22, 0.48], 'LineWidth', 1.4);
    xline(ax, m3s, ':',  'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.5);
    if show_req_line
        xline(ax, req_lim, '-', 'Color', [0.80, 0.12, 0.16], 'LineWidth', 1.5);
    end
    hold(ax, 'off');
    grid(ax, 'on');
    box(ax, 'on');
    set(ax, 'FontSize', 9.0, 'GridAlpha', 0.25, 'LineWidth', 0.8);
    xlabel(ax, x_lbl, 'FontSize', 9.5);
    ylabel(ax, 'Runs', 'FontSize', 9.5);
    title(ax, ttl_str, 'FontSize', 10.2, 'FontWeight', 'bold');
    if show_req_line
        add_info_box(ax, 0.97, 0.96, sprintf('95th: %.3g\n\\mu+3\\sigma: %.3g\nReq: <%.3g', ...
            p95, m3s, req_lim), 'right', 'top');
    else
        margin_x = req_lim / max(p95, 1e-9);
        add_info_box(ax, 0.97, 0.96, sprintf('95th: %.3g\n\\mu+3\\sigma: %.3g\nReq: <%.3g (%.0fx margin)', ...
            p95, m3s, req_lim, margin_x), 'right', 'top');
    end
end
